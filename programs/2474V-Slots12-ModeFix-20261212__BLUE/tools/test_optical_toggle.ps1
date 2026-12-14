$ErrorActionPreference='Stop'
Set-Location (Resolve-Path (Join-Path $PSScriptRoot '..')).Path
$cc=(Resolve-Path 'work\diagnostics\host-gcc\w64devkit\bin\g++.exe').Path
$env:PATH=(Split-Path $cc)+';'+$env:PATH
foreach($alliance in @(0,1,2)){
 & $cc -std=c++20 -Iinclude "-DVALKYRIE_ALLIANCE=$alliance" tests/automatic_toggle_test.cpp -o work/pinnacle/automatic-toggle.exe
 if($LASTEXITCODE){throw 'Compile failed'}
 & .\work\pinnacle\automatic-toggle.exe
 if($LASTEXITCODE){throw 'Automatic controller failed'}
}
& $cc -std=c++20 -Iinclude tests/optical_mechanism_test.cpp src/mechanisms.cpp src/lift_control.cpp tests/telemetry_host_stub.cpp -o work/pinnacle/optical-mechanism.exe
if($LASTEXITCODE){throw 'Mechanism compile failed'}
& .\work\pinnacle\optical-mechanism.exe
if($LASTEXITCODE){throw 'Mechanism test failed'}
& $cc -std=c++20 -Iinclude tests/optical_adapter_test.cpp src/optical_toggle.cpp tests/telemetry_host_stub.cpp -o work/pinnacle/optical-adapter.exe
if($LASTEXITCODE){throw 'Adapter compile failed'}
& .\work\pinnacle\optical-adapter.exe
if($LASTEXITCODE){throw 'Adapter test failed'}
