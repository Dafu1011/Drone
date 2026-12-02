param([Parameter(Mandatory=$true)][string]$Address,[string]$NodePath)
$ErrorActionPreference='Stop'
. (Join-Path $PSScriptRoot 'Resolve-Node.ps1')
$node=Resolve-MapNode -RequestedPath $NodePath
& $node (Join-Path $PSScriptRoot 'lan-share.mjs') $Address
exit $LASTEXITCODE
