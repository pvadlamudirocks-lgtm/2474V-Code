$ErrorActionPreference='Stop'
Set-Location (Resolve-Path (Join-Path $PSScriptRoot '..')).Path
$cc=(Resolve-Path work/diagnostics/host-gcc/w64devkit/bin/g++.exe).Path
$env:PATH=(Split-Path $cc)+';'+$env:PATH
& $cc -std=c++20 -O0 -Iinclude tests/passive_recorder_test.cpp -o work/pinnacle/passive-recorder.exe
if($LASTEXITCODE){throw 'Passive gate compile failed'}
& .\work\pinnacle\passive-recorder.exe
if($LASTEXITCODE){throw 'Passive gate test failed'}
& node tests/passive_recorder_contract_test.cjs
if($LASTEXITCODE){throw 'Passive integration contract failed'}
& .\tools\test_motor_tolerance.ps1
if($LASTEXITCODE){throw 'Motor/runtime protection regression failed'}
& .\tools\test_rapid_calibration.ps1
if($LASTEXITCODE){throw 'Recorder regression failed'}
