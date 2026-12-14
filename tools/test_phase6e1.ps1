param([string]$Compiler='work\diagnostics\host-gcc\w64devkit\bin\g++.exe')
$ErrorActionPreference='Stop'
$root=(Resolve-Path (Join-Path $PSScriptRoot '..')).Path
if((Get-Location).Path -ine $root){throw 'Run from project root'}
$cc=(Resolve-Path $Compiler).Path;$env:PATH=(Split-Path $cc)+';'+$env:PATH
$env:TMP=Join-Path $root 'work\diagnostics\tmp';$env:TEMP=$env:TMP
function Test([string]$name,[string[]]$sources){
  $out=Join-Path $root "work\phase6e1\$name.exe"
  & $cc -std=c++17 -O1 -g -Iinclude @sources -o $out
  if($LASTEXITCODE -ne 0){throw "Compile failed: $name"}
  & $out
  if($LASTEXITCODE -ne 0){throw "Tests failed: $name"}
}
Test 'phase6e1' @('tests/phase6e1_test.cpp','work/phase6e1/native_output_guard.cpp','work/phase6e1/native_motion.cpp')
Test 'native-guard' @('tests/native_output_guard_test.cpp','work/phase6e1/native_output_guard.cpp','work/phase6e1/native_motion.cpp')
Test 'driver' @('tests/driver_control_test.cpp','src/driver_control.cpp')
Test 'interlock' @('tests/interlock_test.cpp')
