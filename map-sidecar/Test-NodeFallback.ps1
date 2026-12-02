$ErrorActionPreference = 'Stop'
. (Join-Path $PSScriptRoot 'Resolve-Node.ps1')
$originalPath = $env:PATH
try {
    $env:PATH = "$env:SystemRoot\System32;$env:SystemRoot"
    if (Get-Command node.exe -ErrorAction SilentlyContinue) { throw 'Test requires Node to be absent from PATH.' }
    $resolved = Resolve-MapNode
    Write-Host ('Resolved without PATH: ' + $resolved)
    & $resolved --version
    if ($LASTEXITCODE -ne 0) { throw 'Resolved Node failed to execute.' }
    $rejected = $false
    try { Resolve-MapNode -RequestedPath (Join-Path $PSScriptRoot 'missing-node.exe') | Out-Null } catch { $rejected = $true }
    if (-not $rejected) { throw 'Invalid explicit path was accepted.' }
    & (Join-Path $PSScriptRoot 'Test-Launcher.ps1')
    & (Join-Path $PSScriptRoot 'Start-Live.ps1') -AttachOnly
} finally { $env:PATH = $originalPath }
