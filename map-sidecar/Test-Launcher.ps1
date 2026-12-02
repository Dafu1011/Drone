$scriptPath = Join-Path $PSScriptRoot 'Start-Live.ps1'
$tokens = $null
$parseErrors = $null
$null = [System.Management.Automation.Language.Parser]::ParseFile($scriptPath, [ref]$tokens, [ref]$parseErrors)
if ($parseErrors.Count -gt 0) {
    $parseErrors | Format-List
    exit 1
}
Write-Host ('Parser OK. PowerShell version: ' + $PSVersionTable.PSVersion)
$bytes = [System.IO.File]::ReadAllBytes($scriptPath)
if ($bytes[0] -ne 239 -or $bytes[1] -ne 187 -or $bytes[2] -ne 191) {
    throw 'Expected UTF-8 BOM for Windows PowerShell compatibility.'
}
Write-Host 'UTF-8 BOM OK.'
