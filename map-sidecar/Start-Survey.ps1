$ErrorActionPreference='Stop'
$root=$PSScriptRoot
$exe=Join-Path (Split-Path $root) 'EmbodiedCity\Windows\TrafficSimulation.exe'
$settings=Join-Path $root 'survey-settings.json'
$log=Join-Path $root 'data\survey-runtime.log'
$p=Start-Process -FilePath $exe -ArgumentList '-RenderOffscreen','-windowed','-ResX=960','-ResY=540','-nosound','-unattended',"-settings=$settings","-abslog=$log" -WorkingDirectory (Split-Path $exe) -WindowStyle Hidden -PassThru
$p.Id | Set-Content (Join-Path $root 'data\survey-launcher.pid')
