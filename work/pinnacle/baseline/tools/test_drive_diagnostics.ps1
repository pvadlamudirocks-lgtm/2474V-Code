param([string]$Zig='work\diagnostics\host-toolchain\zig-windows-x86_64-0.13.0\zig.exe')
$ErrorActionPreference='Stop'
$root=(Resolve-Path (Join-Path $PSScriptRoot '..')).Path
if((Get-Location).Path -ine $root){throw 'Run from project root'}
$compiler=(Resolve-Path $Zig).Path
$env:ZIG_GLOBAL_CACHE_DIR=Join-Path $root 'work\diagnostics\zig-global-cache'
$env:ZIG_LOCAL_CACHE_DIR=Join-Path $root 'work\diagnostics\zig-local-cache'
$env:TEMP=Join-Path $root 'work\diagnostics\tmp';$env:TMP=$env:TEMP
function Test([string]$name,[string[]]$sources,[string[]]$extra=@()){
    $out=Join-Path $root ("work\diagnostics\test-"+$name+'.exe')
    & $compiler c++ -std=c++17 -O1 -g -Iinclude -Iwork/diagnostics @extra @sources -o $out
    if($LASTEXITCODE -ne 0){throw "Compile failed: $name"}
    & $out
    if($LASTEXITCODE -ne 0){throw "Test failed: $name"}
    Write-Output "PASS suite=$name"
}
Test 'diagnostics-hh1' @('tests/drive_diagnostics_test.cpp','src/driver_control.cpp')
Test 'diagnostics-hh0' @('tests/drive_diagnostics_test.cpp','src/driver_control.cpp') @('-DVALKYRIE_HEADING_HOLD=0')
Test 'driver' @('tests/driver_control_test.cpp','src/driver_control.cpp')
Test 'lift' @('tests/lift_control_test.cpp','src/lift_control.cpp')
Test 'mechanisms' @('tests/mechanisms_test.cpp','src/mechanisms.cpp','src/lift_control.cpp')
Test 'interlock' @('tests/interlock_test.cpp')
Test 'live-recovery' @('work/diagnostics/live_recovery_test.cpp')
Test 'bench-recovery' @('work/diagnostics/bench_recovery_test.cpp')
