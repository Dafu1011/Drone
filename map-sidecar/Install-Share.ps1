$ErrorActionPreference='Stop'
$toolsDir=Join-Path $PSScriptRoot 'tools'
New-Item -ItemType Directory -Force -Path $toolsDir | Out-Null
[Net.ServicePointManager]::SecurityProtocol=[Net.SecurityProtocolType]::Tls12
$assetName=if($env:PROCESSOR_ARCHITECTURE -eq 'ARM64'){'cloudflared-windows-arm64.exe'}else{'cloudflared-windows-amd64.exe'}
$temporary=Join-Path $toolsDir 'cloudflared.exe.download'
$destination=Join-Path $toolsDir 'cloudflared.exe'
Write-Host 'Downloading cloudflared from the official Cloudflare release...'
Invoke-WebRequest -UseBasicParsing -Uri "https://github.com/cloudflare/cloudflared/releases/latest/download/$assetName" -OutFile $temporary
$signature=Get-AuthenticodeSignature -LiteralPath $temporary
if($signature.Status -ne 'Valid' -or $signature.SignerCertificate.Subject -notmatch 'O="?Cloudflare, Inc\.') {throw 'Valid Cloudflare Authenticode signature required. Download was not installed.'}
Move-Item -LiteralPath $temporary -Destination $destination -Force
& $destination --version
if($LASTEXITCODE -ne 0){throw 'cloudflared verification failed.'}
Write-Host 'Installed. Start sharing with .\Start-Share.ps1'
