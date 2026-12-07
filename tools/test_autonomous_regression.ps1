$ErrorActionPreference='Stop'
Set-Location (Resolve-Path (Join-Path $PSScriptRoot '..')).Path
node tools/extract_autonomous_regression.cjs
if($LASTEXITCODE){throw 'Extraction failed'}
$cc=(Resolve-Path work/diagnostics/host-gcc/w64devkit/bin/g++.exe).Path
$env:PATH=(Split-Path $cc)+';'+$env:PATH
foreach($name in @('dispatch','entry')){
 $sources=@("tests/autonomous_$($name)_regression_test.cpp")
 if($name -eq 'entry'){$sources+='src/lift_control.cpp'}
 & $cc -std=c++20 -O0 -Wall -Wextra -Iinclude -Iwork/autonomous-regression @sources -o "work/autonomous-regression/$name.exe"
 if($LASTEXITCODE){throw "$name compile failed"}
 & ".\work\autonomous-regression\$name.exe"
 if($LASTEXITCODE){throw "$name regression failed"}
}

& $cc -std=c++20 -O0 -Wall -Wextra -Iinclude -Iwork/autonomous-regression tests/auton_commands_test.cpp src/auton_commands.cpp src/lift_control.cpp tests/telemetry_host_stub.cpp -o work/autonomous-regression/commands.exe
if($LASTEXITCODE){throw 'Command regression compile failed'}
& .\work\autonomous-regression\commands.exe
if($LASTEXITCODE){throw 'Command regression failed'}
