param(
    [string]$Python = 'C:\hjy\software\anconda\envs\airport\python.exe'
)
$ErrorActionPreference = 'Stop'
$baseUrl = 'http://127.0.0.1:8771'
$entry = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '..\CityAVOS\predict_main.py')).Path
$Python = (Resolve-Path -LiteralPath $Python).Path
$logDir = Join-Path $PSScriptRoot 'coverage_runs\prediction-live-ui'
[void][IO.Directory]::CreateDirectory($logDir)

function Read-LiveState {
    Invoke-RestMethod "$baseUrl/api/prediction/live/state" -TimeoutSec 10
}

function Assert-Idle($state) {
    if ($state.status -notin @('readonly', 'error', 'disconnected', 'complete') -or
        $state.flightActive -or $state.controlAcquisitionPending -or $state.commandPending) {
        throw 'Finish the flight or pending command in the 8771 page before restarting.'
    }
}

$owners = @(Get-NetTCPConnection -State Listen | Where-Object LocalPort -eq 8771 |
    Select-Object -ExpandProperty OwningProcess -Unique)
if ($owners.Count -gt 1) { throw 'Multiple processes listen on port 8771.' }
if ($owners.Count -eq 1) {
    $old = Get-Process -Id $owners[0]
    [void]$old.Handle
    $info = Get-CimInstance Win32_Process -Filter ("ProcessId = {0}" -f $old.Id)
    $scriptArg = '(?:^|\s)"?(?:' + [regex]::Escape($entry) + '|(?:\.\\)?predict_main\.py)"?(?=\s|$)'
    if ($old.ProcessName -notin @('python', 'pythonw') -or !$info.CommandLine -or
        $info.CommandLine.Replace('/', '\') -notmatch $scriptArg) {
        throw 'Another application owns port 8771.'
    }
    $health = Invoke-RestMethod "$baseUrl/api/prediction/health" -TimeoutSec 10
    if ($health.service -ne 'exploration-preassessment' -or $health.schema -ne 1) {
        throw 'The listener did not identify itself as the prediction service.'
    }
    $state = Read-LiveState
    Assert-Idle $state
    $sessionId = $state.sessionId
    if ($state.connected -or $state.workerActive) {
        $request = @{sessionId = $sessionId; observationOnly = $true} | ConvertTo-Json -Compress
        Invoke-RestMethod "$baseUrl/api/prediction/live/disconnect" -Method Post -ContentType 'application/json' -Body $request -TimeoutSec 10 | Out-Null
        $deadline = [DateTime]::UtcNow.AddSeconds(30)
        do {
            $state = Read-LiveState
            if ($state.sessionId -ne $sessionId) { throw 'The live session changed during restart.' }
            if (!$state.workerActive -and !$state.connected -and !$state.commandPending) { break }
            if ([DateTime]::UtcNow -ge $deadline) { throw 'The camera worker is still closing.' }
            Start-Sleep -Milliseconds 200
        } while ($true)
    }
    # Use the flight controller's existing exclusive lease to close the gap
    # between the final state check and stopping this specific process.
    $leaseDir = Join-Path $PSScriptRoot 'coverage_runs\exploration'
    [void][IO.Directory]::CreateDirectory($leaseDir)
    $lease = [IO.FileStream]::new((Join-Path $leaseDir 'controller.lock'), [IO.FileMode]::CreateNew,
        [IO.FileAccess]::Write, [IO.FileShare]::None, 4096, [IO.FileOptions]::DeleteOnClose)
    try {
        $state = Read-LiveState
        Assert-Idle $state
        if ($state.connected -or $state.workerActive -or $state.sessionId -ne $sessionId) {
            throw 'A camera session opened during restart.'
        }
        Stop-Process -InputObject $old -ErrorAction Stop
        if (!$old.WaitForExit(10000)) { throw 'The old service is still running.' }
    } finally {
        $lease.Dispose()
        $old.Dispose()
    }
}

$prefix = Join-Path $logDir ('preview-8771-' + (Get-Date -Format 'yyyyMMdd-HHmmss-fff'))
$savedPath = $env:Path
try {
    $env:Path = (Join-Path (Split-Path -Parent $Python) 'Library\bin') + ';' + $savedPath
    $new = Start-Process -FilePath $Python -ArgumentList @('-B', '-u', ('"{0}"' -f $entry), '--port', '8771', '--no-browser') -WorkingDirectory $PSScriptRoot -WindowStyle Hidden -PassThru -RedirectStandardOutput "$prefix.stdout.log" -RedirectStandardError "$prefix.stderr.log"
} finally {
    $env:Path = $savedPath
}
$deadline = [DateTime]::UtcNow.AddSeconds(30)
do {
    if ($new.HasExited) { throw "Service exited. See $prefix.stderr.log" }
    try { $ready = Invoke-RestMethod "$baseUrl/api/prediction/health" -TimeoutSec 2 } catch { $ready = $null }
    if ($ready.service -eq 'exploration-preassessment' -and $ready.schema -eq 1) {
        $listener = Get-NetTCPConnection -State Listen -LocalPort 8771
        if ($listener.OwningProcess -contains $new.Id) {
            Write-Output ("Prediction service ready at {0}/ (PID {1})" -f $baseUrl, $new.Id)
            return
        }
    }
    Start-Sleep -Milliseconds 250
} while ([DateTime]::UtcNow -lt $deadline)
throw "Service did not become ready. See $prefix.stderr.log"
