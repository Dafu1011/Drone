param([string]$NodePath)
$ErrorActionPreference = 'Stop'
Set-Location -LiteralPath $PSScriptRoot
. (Join-Path $PSScriptRoot 'Resolve-Node.ps1')
$node = Resolve-MapNode -RequestedPath $NodePath
& $node (Join-Path $PSScriptRoot 'server.mjs')
