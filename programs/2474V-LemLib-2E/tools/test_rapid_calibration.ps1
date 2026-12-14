$ErrorActionPreference='Stop'
Set-Location (Resolve-Path (Join-Path $PSScriptRoot '..')).Path
$cc=(Resolve-Path 'work\diagnostics\host-gcc\w64devkit\bin\g++.exe').Path;$env:PATH=(Split-Path $cc)+';'+$env:PATH
& $cc -std=c++20 -O0 -Wall -Wextra -Iinclude tests/rapid_calibration_test.cpp -o work/pinnacle/rapid.exe
if($LASTEXITCODE){throw 'Rapid compile failed'}
& .\work\pinnacle\rapid.exe
if($LASTEXITCODE){throw 'Rapid test failed'}
& $cc -std=c++20 -O0 -Wall -Wextra -Itests/rapid_mock -Iinclude tests/telemetry_producer_test.cpp src/telemetry_queue.cpp -o work/pinnacle/telemetry-producer.exe
if($LASTEXITCODE){throw 'Producer compile failed'}
& .\work\pinnacle\telemetry-producer.exe
if($LASTEXITCODE){throw 'Producer test failed'}
& node tests/calibration_analysis_test.cjs
if($LASTEXITCODE){throw 'Analysis test failed'}
