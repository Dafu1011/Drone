param([string]$NodePath,[string]$CloudflaredPath)
$ErrorActionPreference='Stop'
. (Join-Path $PSScriptRoot 'Resolve-Node.ps1')
$node=Resolve-MapNode -RequestedPath $NodePath
if(-not $CloudflaredPath){
 $installed=Get-Command cloudflared.exe -CommandType Application -ErrorAction SilentlyContinue | Select-Object -First 1
 if($installed){$CloudflaredPath=$installed.Source}else{$CloudflaredPath=Join-Path $PSScriptRoot 'tools\cloudflared.exe'}
}
if(-not(Test-Path -LiteralPath $CloudflaredPath -PathType Leaf)){ & (Join-Path $PSScriptRoot 'Install-Share.ps1') }
if(-not(Test-Path -LiteralPath $CloudflaredPath -PathType Leaf)){throw 'cloudflared not found at the requested path.'}
& $node (Join-Path $PSScriptRoot 'share.mjs') $CloudflaredPath
exit $LASTEXITCODE

