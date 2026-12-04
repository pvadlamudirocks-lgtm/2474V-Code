param([string]$Compiler='work\diagnostics\host-gcc\w64devkit\bin\g++.exe')
$ErrorActionPreference='Stop'
Set-Location -LiteralPath (Resolve-Path (Join-Path $PSScriptRoot '..')).Path
if(Test-Path -LiteralPath $Compiler){$cc=(Resolve-Path -LiteralPath $Compiler).Path}else{$cc=(Get-Command $Compiler -ErrorAction Stop).Source}
$env:PATH=(Split-Path $cc)+';'+$env:PATH
$out=Join-Path (Get-Location) 'work\pinnacle'
New-Item -ItemType Directory -Force $out | Out-Null
function Invoke-Suite([string]$name,[string[]]$sources,[string[]]$flags=@()) {
    $exe=Join-Path $out ($name+'.exe')
    & $cc -std=c++20 -O0 -Iinclude @flags @sources -o $exe
    if($LASTEXITCODE -ne 0){throw "$name compilation failed"}
    & $exe
    if($LASTEXITCODE -ne 0){throw "$name failed"}
    Write-Host "$name PASSED"
}
foreach($test in @('pinnacle_offline','pinnacle_navigation')){
    Invoke-Suite $test @("tests/$($test)_test.cpp",'src/pinnacle_offline.cpp','src/pinnacle_executor.cpp','src/pinnacle_navigation.cpp')
}
foreach($mode in @(1,9)){
    Invoke-Suite "logger-$mode" @('tests/pinnacle_logger_test.cpp','src/pinnacle_logger.cpp','src/rapid_calibration.cpp','tests/telemetry_host_stub.cpp','src/pinnacle_offline.cpp','src/pinnacle_navigation.cpp') @("-DVALKYRIE_PINNACLE_CALIBRATION_MODE=$mode")
}
Invoke-Suite 'calibration-menu' @('tests/pinnacle_calibration_menu_test.cpp','src/pinnacle_logger.cpp','src/rapid_calibration.cpp','tests/telemetry_host_stub.cpp','src/pinnacle_menu.cpp','src/pinnacle_offline.cpp','src/pinnacle_navigation.cpp') @('-DVALKYRIE_AUTON_COMMAND_INTERFACE=9')
Invoke-Suite 'driver' @('tests/driver_control_test.cpp','src/driver_control.cpp')
Invoke-Suite 'geometry-shadow' @('tests/geometry_shadow_test.cpp','src/pinnacle_offline.cpp','src/pinnacle_navigation.cpp','src/lift_control.cpp')
