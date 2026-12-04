$ErrorActionPreference='Stop'
Set-Location (Resolve-Path (Join-Path $PSScriptRoot '..')).Path
$cc=(Resolve-Path work/diagnostics/host-gcc/w64devkit/bin/g++.exe).Path;$env:PATH=(Split-Path $cc)+';'+$env:PATH
foreach($case in @(@('retired','tests/recovery_retirement_test.cpp'),@('bench','work/diagnostics/bench_recovery_test.cpp'))){
 & $cc -std=c++20 -O0 -Iinclude -Iwork/diagnostics $case[1] -o ('work/pinnacle/recovery-'+$case[0]+'.exe')
 if($LASTEXITCODE){throw 'Recovery fixture compile failed'}
 & ('work/pinnacle/recovery-'+$case[0]+'.exe')
 if($LASTEXITCODE){throw 'Recovery fixture failed'}
}