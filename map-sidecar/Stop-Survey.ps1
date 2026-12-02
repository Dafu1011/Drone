$ErrorActionPreference='Stop'
$settings=Join-Path $PSScriptRoot 'survey-settings.json'
$matches=Get-CimInstance Win32_Process | Where-Object { $_.Name -like 'TrafficSimulation*.exe' -and $_.CommandLine -and $_.CommandLine.Contains($settings) }
foreach($item in $matches){
 # Only the dedicated survey command line is selected; task simulator paths are excluded.
 $result=Invoke-CimMethod -InputObject $item -MethodName Terminate
 if($result.ReturnValue -ne 0){Write-Warning ('Survey shutdown returned '+$result.ReturnValue)}
}
