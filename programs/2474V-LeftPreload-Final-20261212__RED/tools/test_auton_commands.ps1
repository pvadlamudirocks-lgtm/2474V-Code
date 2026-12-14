param([string]$Compiler='work\diagnostics\host-gcc\w64devkit\bin\g++.exe')
$ErrorActionPreference='Stop'
$root=(Resolve-Path (Join-Path $PSScriptRoot '..')).Path
if((Get-Location).Path -ine $root){throw 'Run from the project root'}
$out=Join-Path $root 'work\auton-command-interface'
New-Item -ItemType Directory -Force -Path $out | Out-Null
$env:TEMP=$out;$env:TMP=$out
$compiler=(Resolve-Path $Compiler).Path
$env:PATH=(Split-Path $compiler)+';'+$env:PATH
$script:failures=@()
$source=[IO.File]::ReadAllText((Join-Path $root 'src/autons.cpp'))
$start=$source.IndexOf('void pinnacle_commands() {')
$end=$source.IndexOf('// ============================================================================',$start)
if($start -lt 0 -or $end -lt 0){throw 'Missing authored routine'}
[IO.File]::WriteAllText((Join-Path $out 'authored_pinnacle.hpp'),$source.Substring($start,$end-$start),[Text.UTF8Encoding]::new($false))
function Test([string]$name,[string[]]$sources){
    $exe=Join-Path $out ($name+'.exe')
    & $compiler -std=c++20 -O0 -g -Wall -Wextra -Iinclude '-Iwork/auton-command-interface' @sources -o $exe
    if($LASTEXITCODE){throw "Compile failed: $name"}
    & $exe
    if($LASTEXITCODE){$script:failures+=$name;Write-Output "FAIL suite=$name";return}
    Write-Output "PASS suite=$name"
}
Test 'commands' @('tests/auton_commands_test.cpp','src/auton_commands.cpp','src/lift_control.cpp','tests/telemetry_host_stub.cpp')
Test 'driver' @('tests/driver_control_test.cpp','src/driver_control.cpp')
Test 'lift' @('tests/lift_control_test.cpp','src/lift_control.cpp')
Test 'mechanisms' @('tests/mechanisms_test.cpp','src/mechanisms.cpp','src/lift_control.cpp')
# Freeze the rollback and unrelated behavior, not just copied expected constants.
$baseline='57b6183356c1927f0b8882b8291d8bb3d7f654d5'
foreach($path in @('src/driver_runtime.cpp','src/driver_control.cpp','src/driver_pros_adapter.cpp','src/main.cpp','src/chassis.cpp','src/lift_control.cpp','src/mechanisms.cpp','src/mechanisms_pros_adapter.cpp','include/mechanism_config.hpp','include/robot_config.hpp','firmware/LemLib.a','Makefile','common.mk','project.pros')){
    $before=git rev-parse ($baseline+':'+$path);$after=git hash-object --no-filters -- $path
    if($before -ne $after){throw "Protected file changed: $path"}
}
function Section([string]$text,[string]$first,[string]$last){
    $a=$text.IndexOf($first);$b=$text.IndexOf($last,$a)
    if($a -lt 0 -or $b -lt 0){throw 'Missing protected section'}
    return $text.Substring($a,$b-$a).Replace("`r`n","`n")
}
$oldAutons=(git show ($baseline+':src/autons.cpp')) -join "`n"
if((Section $oldAutons 'void pinnacle() {' '// ============================================================================') -cne (Section $source 'void pinnacle() {' '// ============================================================================')){throw 'V8 rollback routine changed'}
$runtime=[IO.File]::ReadAllText((Join-Path $root 'src/robot_runtime.cpp'))
$oldRuntime=(git show ($baseline+':src/robot_runtime.cpp')) -join "`n"
if((Section $oldRuntime 'static void run_lift_timing_test_impl' 'void finish_autonomous()') -cne (Section $runtime 'static void run_lift_timing_test_impl' 'void finish_autonomous()')){throw 'Original V8 runner changed'}
if(-not $source.Contains('constexpr Test selected = Test::pinnacle;')){throw 'Original V8 must remain the default during software review'}
if(-not $runtime.Contains('constexpr bool autonomous_mechanisms_qualified=false;')){throw 'Mechanism qualification changed'}
Write-Output 'PASS baseline hashes, original V8 runner/routine, driver, startup, linked library and default selector'
if($script:failures.Count){throw ('Failed suites: '+($script:failures -join ', '))}
