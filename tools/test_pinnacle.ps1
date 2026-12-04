param([string]$Compiler='work\diagnostics\host-gcc\w64devkit\bin\g++.exe')
$ErrorActionPreference='Stop'
$root=(Resolve-Path (Join-Path $PSScriptRoot '..')).Path
Set-Location $root
$out=Join-Path $root 'work\pinnacle'
New-Item -ItemType Directory -Force $out | Out-Null
$cc=(Resolve-Path $Compiler).Path;$env:PATH=(Split-Path $cc)+';'+$env:PATH;$env:TEMP=$out;$env:TMP=$out
$script:results=@()
function Test([string]$name,[string[]]$sources,[string[]]$includes=@('include'),[string[]]$flags=@()){
 $exe=Join-Path $out ($name+'.exe');$args=@('-std=c++20','-O0','-g','-Wall','-Wextra')
 foreach($i in $includes){$args+=('-I'+$i)}
 $args+=$flags
 & $cc @args @sources -o $exe
 if($LASTEXITCODE){$script:results+="$name COMPILE_FAIL";return}
 & $exe
 $script:results+= "$name EXIT=$LASTEXITCODE"
}
Test 'pinnacle' @('tests/pinnacle_offline_test.cpp','src/pinnacle_offline.cpp','src/pinnacle_executor.cpp','src/pinnacle_navigation.cpp')
foreach($mode in @(1,9)){
 $exe=Join-Path $out "logger-$mode.exe"
 & $cc -std=c++20 -O0 -g -Wall -Wextra -Iinclude "-DVALKYRIE_PINNACLE_CALIBRATION_MODE=$mode" tests/pinnacle_logger_test.cpp src/pinnacle_logger.cpp src/rapid_calibration.cpp tests/telemetry_host_stub.cpp src/pinnacle_offline.cpp src/pinnacle_navigation.cpp -o $exe
 if($LASTEXITCODE){$script:results+="logger_$mode COMPILE_FAIL";continue}
 & $exe
 $script:results+="logger_$mode EXIT=$LASTEXITCODE"
}
Test 'driver' @('tests/driver_control_test.cpp','src/driver_control.cpp')
Test 'lift' @('tests/lift_control_test.cpp','src/lift_control.cpp')
Test 'mechanisms' @('tests/mechanisms_test.cpp','src/mechanisms.cpp','src/lift_control.cpp')
Test 'diagnostics' @('tests/drive_diagnostics_test.cpp','src/driver_control.cpp')
Test 'diagnostics-legacy' @('tests/drive_diagnostics_test.cpp','src/driver_control.cpp') @('include') @('-DVALKYRIE_HH_SPEED_PRIORITY=0')
Test 'diagnostics-bypass' @('tests/drive_diagnostics_test.cpp','src/driver_control.cpp') @('include') @('-DVALKYRIE_HEADING_HOLD=0')
Test 'phase6e1' @('tests/phase6e1_test.cpp','work/phase6e1/native_output_guard.cpp','work/phase6e1/native_motion.cpp')
Test 'interlock' @('tests/interlock_test.cpp')
# The original wrapper extracts until a distant comment. Extract exactly one
# function here without changing the user's original test or authoring code.
$source=[IO.File]::ReadAllText((Join-Path $root 'src/autons.cpp'))
$start=$source.IndexOf('void pinnacle_commands() {');$open=$source.IndexOf('{',$start);$depth=1;$end=$open+1
while($depth -gt 0 -and $end -lt $source.Length){if($source[$end] -eq '{'){$depth++};if($source[$end] -eq '}'){$depth--};$end++}
[IO.File]::WriteAllText((Join-Path $out 'authored_pinnacle.hpp'),$source.Substring($start,$end-$start))
Test 'commands' @('tests/auton_commands_test.cpp','src/auton_commands.cpp','src/lift_control.cpp','tests/telemetry_host_stub.cpp') @('include',$out)
# Candidate files are compiled in their original location; never copied over live runtime.
$candidate=Join-Path $env:USERPROFILE 'Downloads\2474V_Development\Native_Integration'
if(!(Test-Path $candidate)){$candidate=Join-Path $root 'evidence\native_candidate'}
foreach($suite in @('overlap','final_approach','native_stationarity','integrated')){
 $sources=@((Join-Path $candidate "tests\test_$suite.cpp"))
 if($suite -eq 'overlap'){$sources+=Join-Path $candidate 'src\overlap_transit.cpp'}
 if($suite -eq 'final_approach'){$sources+=Join-Path $candidate 'src\final_approach.cpp'}
 if($suite -eq 'integrated'){foreach($f in @('auton_commands','overlap_transit','final_approach')){$sources+=Join-Path $candidate "src\$f.cpp"}}
 Test "candidate_$suite" $sources @((Join-Path $candidate 'include'),'include')
}
$script:results | Set-Content (Join-Path $out 'test-summary.txt')
$script:results
if($script:results | Where-Object {$_ -notmatch 'EXIT=0$'}){throw 'One or more suites failed; inspect test-summary.txt and baseline comparison'}
