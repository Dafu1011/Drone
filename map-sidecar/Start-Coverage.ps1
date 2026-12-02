param(
 [string]$Python = 'C:\hjy\software\anconda\envs\airport\python.exe',
 [int]$Port = 8770,
 [switch]$NoBrowser
)
$ErrorActionPreference='Stop'
if(-not(Test-Path -LiteralPath $Python)){throw "Python not found: $Python"}
$coverageUrl="http://127.0.0.1:$Port"
function Read-CoverageState {
 $request=[System.Net.HttpWebRequest]::Create("$coverageUrl/api/coverage/state")
 $request.Proxy=$null
 $request.Timeout=2000
 $response=$request.GetResponse()
 try {$reader=[System.IO.StreamReader]::new($response.GetResponseStream());try{return ($reader.ReadToEnd() | ConvertFrom-Json)}finally{$reader.Dispose()}}finally{$response.Dispose()}
}
$running=$false
try {
 $state=Read-CoverageState
 $running=($state.schema -eq 1 -and $null -ne $state.metrics)
} catch {}
if(-not $running){
 & $Python -c 'import numpy, scipy, cv2, PIL'
 if($LASTEXITCODE -ne 0){throw 'Install coverage_mission/requirements.txt in the selected Python environment.'}
 $logDir=Join-Path $PSScriptRoot 'coverage_runs'
 New-Item -ItemType Directory -Path $logDir -Force | Out-Null
 $process=Start-Process -FilePath $Python -ArgumentList '-u','-m','coverage_mission.server','--port',"$Port" -WorkingDirectory $PSScriptRoot -WindowStyle Hidden -PassThru -RedirectStandardOutput (Join-Path $logDir 'server.log') -RedirectStandardError (Join-Path $logDir 'server-error.log')
 $process.Id | Set-Content -LiteralPath (Join-Path $logDir 'server.pid')
 for($attempt=0;$attempt -lt 120;$attempt++){
  Start-Sleep -Milliseconds 500
  try {$state=Read-CoverageState;if($state.schema -eq 1){$running=$true;break}} catch {}
  if($process.HasExited){throw "Coverage server exited. See $logDir/server-error.log"}
 }
 if(-not $running){throw "Coverage server did not become ready: $coverageUrl"}
}
Write-Host "Coverage console: $coverageUrl"
Write-Host 'Default: calibrated District01 atlas when available. AirSim flight starts only from the explicit live controls.'
if(-not $NoBrowser){Start-Process $coverageUrl}
