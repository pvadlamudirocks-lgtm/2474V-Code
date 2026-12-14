param([string]$Compiler='work\diagnostics\host-gcc\w64devkit\bin\g++.exe')
$ErrorActionPreference='Stop'
$root=(Resolve-Path (Join-Path $PSScriptRoot '..')).Path
Set-Location -LiteralPath $root
$cc=(Resolve-Path -LiteralPath $Compiler).Path
$env:PATH=(Split-Path $cc)+';'+$env:PATH
$out=Join-Path $root 'work/geometry-calibration'
New-Item -ItemType Directory -Force -Path $out|Out-Null
foreach($selection in @(0,1)){
 $exe=Join-Path $out "geometry-$selection.exe"
 & $cc -std=c++20 -O0 -Wall -Wextra -Iinclude "-DVALKYRIE_TRACKING_GEOMETRY=$selection" tests/robot_geometry_test.cpp src/lift_control.cpp src/mechanisms.cpp tests/telemetry_host_stub.cpp -o $exe
 if($LASTEXITCODE){throw "Geometry test compilation failed selection=$selection"}
 & $exe
 if($LASTEXITCODE){throw "Geometry test failed selection=$selection"}
}
& $cc -std=c++20 -O0 -Iinclude tests/geometry_shadow_test.cpp src/pinnacle_offline.cpp src/pinnacle_navigation.cpp src/lift_control.cpp -o (Join-Path $out 'shadow.exe')
if($LASTEXITCODE){throw 'Shadow test compilation failed'}
& (Join-Path $out 'shadow.exe')
if($LASTEXITCODE){throw 'Shadow regression failed'}
Write-Host 'PASS measured geometry selections 0/1 and existing shadow/fallback/envelope regression'
