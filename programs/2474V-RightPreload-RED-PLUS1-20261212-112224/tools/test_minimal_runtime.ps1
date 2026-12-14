$ErrorActionPreference='Stop'
Set-Location (Resolve-Path (Join-Path $PSScriptRoot '..')).Path
& .\tools\test_urgent_driver.ps1
if($LASTEXITCODE){throw 'Focused runtime/passive/motor/rapid regression failed'}
$cc=(Resolve-Path work/diagnostics/host-gcc/w64devkit/bin/g++.exe).Path
$env:PATH=(Split-Path $cc)+';'+$env:PATH
& $cc -std=c++20 -O0 -Iinclude -Iwork/continuity tests/manual_startup_test.cpp -o work/pinnacle/manual-startup.exe
if($LASTEXITCODE){throw 'Actual startup extraction compile failed'}
& .\work\pinnacle\manual-startup.exe
if($LASTEXITCODE){throw 'Startup fallback regression failed'}
