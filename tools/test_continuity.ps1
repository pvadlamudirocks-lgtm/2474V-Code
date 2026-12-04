$ErrorActionPreference='Stop'
Set-Location (Resolve-Path (Join-Path $PSScriptRoot '..')).Path
node tools/extract_continuity_runtime.cjs
if($LASTEXITCODE){throw 'Runtime extraction failed'}
$cc=(Resolve-Path work/diagnostics/host-gcc/w64devkit/bin/g++.exe).Path;$env:PATH=(Split-Path $cc)+';'+$env:PATH
& $cc -std=c++20 -O0 -Wall -Wextra -Iinclude -Iwork/continuity tests/continuity_runtime_test.cpp -o work/continuity/runtime.exe
if($LASTEXITCODE){throw 'Runtime test compile failed'}
& .\work\continuity\runtime.exe
if($LASTEXITCODE){throw 'Runtime tests failed'}& $cc -std=c++20 -O0 -Iinclude -Iwork/continuity tests/continuity_autonomous_test.cpp src/pinnacle_offline.cpp src/pinnacle_executor.cpp src/pinnacle_navigation.cpp -o work/continuity/autonomous.exe
if($LASTEXITCODE){throw 'Autonomous retention test compile failed'}
& .\work\continuity\autonomous.exe
if($LASTEXITCODE){throw 'Autonomous retention test failed'}
