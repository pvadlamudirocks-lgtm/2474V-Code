$ErrorActionPreference='Stop'
Set-Location (Resolve-Path (Join-Path $PSScriptRoot '..')).Path
$cc=(Resolve-Path work/diagnostics/host-gcc/w64devkit/bin/g++.exe).Path;$env:PATH=(Split-Path $cc)+';'+$env:PATH
New-Item -ItemType Directory -Force work/motor-tolerance|Out-Null
& $cc -std=c++20 -O0 -Wall -Wextra -Iinclude tests/motor_health_test.cpp -o work/motor-tolerance/health.exe
if($LASTEXITCODE){throw 'Motor policy compile failed'}
& .\work\motor-tolerance\health.exe
if($LASTEXITCODE){throw 'Motor policy failed'}
& .\tools\test_continuity.ps1
if($LASTEXITCODE){throw 'Runtime motor injection failed'}& $cc -std=c++20 -O0 -Iinclude -Iwork/continuity tests/motor_adapter_test.cpp -o work/motor-tolerance/adapter.exe
if($LASTEXITCODE){throw 'Motor adapter compile failed'}
& .\work\motor-tolerance\adapter.exe
if($LASTEXITCODE){throw 'Motor adapter injection failed'}
& $cc -std=c++20 -O0 -Iinclude tests/motor_sampler_test.cpp src/motor_health.cpp tests/telemetry_host_stub.cpp -o work/motor-tolerance/sampler.exe
if($LASTEXITCODE){throw 'Motor sampler compile failed'}
& .\work\motor-tolerance\sampler.exe
if($LASTEXITCODE){throw 'Motor sampler injection failed'}
