param(
 [switch]$AttachOnly,
 [switch]$SkipAtlasBuild,
 [int]$Port = 41451,
 [string]$NodePath,
 [string]$Python = 'C:\hjy\software\anconda\envs\airport\python.exe'
)
$ErrorActionPreference='Stop'
$root=$PSScriptRoot
. (Join-Path $root 'Resolve-Node.ps1')
New-Item -ItemType Directory -Path (Join-Path $root 'data') -Force | Out-Null
function Test-TcpPort([int]$Number) {
 $client=[System.Net.Sockets.TcpClient]::new()
 try {$task=$client.ConnectAsync('127.0.0.1',$Number);if(-not $task.Wait(500)){return $false};return $client.Connected} catch {return $false} finally {$client.Dispose()}
}
if(-not(Test-Path -LiteralPath $Python)){throw "找不到 Python：$Python。请用 -Python 指定安装了 airsim、numpy、Pillow 的 Python。"}
if(-not(Test-TcpPort 8765)){
 $node = Resolve-MapNode -RequestedPath $NodePath
 Write-Host ('Node.js: ' + $node)
 Start-Process -FilePath $node -ArgumentList ('"' + (Join-Path $root 'server.mjs') + '"') -WorkingDirectory $root -WindowStyle Hidden -RedirectStandardOutput (Join-Path $root 'data\server.log') -RedirectStandardError (Join-Path $root 'data\server-error.log') | Out-Null
}
if(-not $AttachOnly -and -not(Test-TcpPort $Port)){
 if($Port -ne 41451){throw '自启动配置端口为41451，其他端口请使用 -AttachOnly。'}
 $exe=Join-Path (Split-Path $root) 'EmbodiedCity\Windows\TrafficSimulation.exe'
 $settings=Join-Path $root 'airsim-settings.json'
 Start-Process -FilePath $exe -ArgumentList '-RenderOffscreen','-windowed','-ResX=960','-ResY=540','-nosound','-unattended',"-settings=$settings" -WorkingDirectory (Split-Path $exe) -WindowStyle Hidden | Out-Null
}
if(-not(Test-TcpPort 8766)){
 Start-Process -FilePath $Python -ArgumentList '-u',(Join-Path $root 'airsim_bridge.py'),'--port',$Port -WorkingDirectory $root -WindowStyle Hidden -RedirectStandardOutput (Join-Path $root 'data\bridge.log') -RedirectStandardError (Join-Path $root 'data\bridge-error.log') | Out-Null
}
if(-not $SkipAtlasBuild -and -not(Test-TcpPort 8768) -and -not(Test-TcpPort 8767)){
 Start-Process -FilePath $Python -ArgumentList '-u',(Join-Path $root 'ensure_atlas.py'),'--port',$Port -WorkingDirectory $root -WindowStyle Hidden -RedirectStandardOutput (Join-Path $root 'data\atlas.log') -RedirectStandardError (Join-Path $root 'data\atlas-error.log') | Out-Null
}
Write-Host '全局地图会按场景指纹自动复用；首次启动需要独立预采集，请查看网页建图状态。'
Write-Host '地图地址：http://127.0.0.1:8765'
Write-Host '后台自动等待连接并记录。飞行任务负责设置起点和控制无人机；桥接不控制飞行。'
