param([string]$MissionPlanner = "${env:ProgramFiles(x86)}\Mission Planner")
$ErrorActionPreference = 'Stop'
$framework = Join-Path $env:WINDIR 'Microsoft.NET\Framework\v4.0.30319'
$libraries = 'MissionPlanner.exe','MissionPlanner.ArduPilot.dll','MAVLink.dll',
    'MissionPlanner.Controls.dll','GMap.NET.Core.dll','GMap.NET.WindowsForms.dll',
    'MissionPlanner.Utilities.dll','MissionPlanner.Maps.dll','MissionPlanner.Comms.dll',
    'Interfaces.dll','GMap.NET.Drawing.dll'
$references = foreach ($library in $libraries) {
    '/reference:' + (Resolve-Path (Join-Path $MissionPlanner $library)).Path
}
& "$framework\csc.exe" /nologo /codepage:65001 /target:library "/reference:$framework\netstandard.dll" "/out:$PSScriptRoot\DualPosition.dll" $references "$PSScriptRoot\DualPosition.cs"
exit $LASTEXITCODE
