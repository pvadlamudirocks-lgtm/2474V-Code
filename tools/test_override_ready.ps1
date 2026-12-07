param([string]$Compiler='work\diagnostics\host-gcc\w64devkit\bin\g++.exe',[switch]$VerifyNative,[switch]$LeavePoweredMenu)
$ErrorActionPreference='Stop'
$root=(Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '..')).Path
Set-Location -LiteralPath $root
if($LeavePoweredMenu -and !$VerifyNative){throw 'LeavePoweredMenu requires VerifyNative'}
$cc=if(Test-Path -LiteralPath $Compiler){(Resolve-Path -LiteralPath $Compiler).Path}else{(Get-Command g++ -ErrorAction Stop).Source}
$node=(Get-Command node -ErrorAction Stop).Source
$env:PATH=(Split-Path -Parent $cc)+';'+$env:PATH
$out=Join-Path $root ('work/override-ready-'+[DateTime]::Now.ToString('yyyyMMdd-HHmmss')+'-'+[Guid]::NewGuid().ToString('N').Substring(0,6))
New-Item -ItemType Directory -Path $out|Out-Null
function Checked([string]$Executable,[string[]]$Arguments){
 & $Executable @Arguments
 if($LASTEXITCODE -ne 0){throw "Failed: $Executable $($Arguments -join ' ') (exit $LASTEXITCODE)"}
}
function HostTest([string]$Name,[string[]]$Sources,[string[]]$Flags=@(),[switch]$Strict){
 $exe=Join-Path $out ($Name+'.exe');$opts=@('-std=c++20','-O0','-Wall','-Wextra','-Iinclude')
 if($Strict){$opts+='-Werror'}
 Checked $cc ($opts+$Flags+$Sources+@('-o',$exe));Checked $exe @()
}
foreach($tracking in @(0,1)){
 HostTest "offline-$tracking" @('tests/pinnacle_offline_test.cpp','src/pinnacle_offline.cpp','src/pinnacle_executor.cpp','src/pinnacle_navigation.cpp') @("-DVALKYRIE_TRACKING_GEOMETRY=$tracking") -Strict
 HostTest "geometry-$tracking" @('tests/robot_geometry_test.cpp','src/lift_control.cpp','src/mechanisms.cpp','tests/telemetry_host_stub.cpp') @("-DVALKYRIE_TRACKING_GEOMETRY=$tracking")
}
HostTest navigation @('tests/pinnacle_navigation_test.cpp','src/pinnacle_navigation.cpp','src/pinnacle_offline.cpp') -Strict
HostTest powered-menu @('tests/powered_test_menu_test.cpp') -Strict
Checked $node @('tools/override_planner.cjs','self-test')
Checked $node @('tools/override_endpoint_review.cjs','self-test')
$draft=Join-Path $out 'synthetic-project'
Checked $node @('tools/override_planner.cjs','plan','docs/override-synthetic-survey.json',$draft)
Checked $node @('tools/override_planner.cjs','import',(Join-Path $draft 'SYNTHETIC_TEST.path.jerryio'),(Join-Path $out 'import.json'),'docs/override-synthetic-survey.json')
Checked $node @('tools/override_planner.cjs','ranges','docs/override-distance-survey-template.json',(Join-Path $out 'incomplete-ranges.json'))
& $node tools/override_planner.cjs plan docs/override-field-template.json (Join-Path $out 'must-not-exist')
if($LASTEXITCODE -eq 0){throw 'Unset field unexpectedly generated a route'}
# Use a child PowerShell so mock wrapper environment and cwd cannot affect this build.
$ps=(Get-Command powershell.exe -ErrorAction Stop).Source
Checked $ps @('-NoProfile','-ExecutionPolicy','Bypass','-File','tests/build_selection_test.ps1')
if($VerifyNative){
 # Clean, actual PROS link; never upload. First ensure the normal baseline still builds.
 Checked $ps @('-NoProfile','-ExecutionPolicy','Bypass','-File','tools/build_pinnacle.ps1','-Clean','-Interface','2','-Calibration','0','-Alliance','0','-TrackingGeometry','0','-PoweredMenu','0')
 Checked $ps @('-NoProfile','-ExecutionPolicy','Bypass','-File','tools/build_pinnacle.ps1','-Clean','-Interface','2','-Calibration','0','-Alliance','0','-TrackingGeometry','0','-PoweredMenu','1')
 if(!$LeavePoweredMenu){Checked $ps @('-NoProfile','-ExecutionPolicy','Bypass','-File','tools/build_pinnacle.ps1','-Clean','-Interface','2','-Calibration','0','-Alliance','0','-TrackingGeometry','0','-PoweredMenu','0')}
}
Write-Host "PASS Override software verification. Output: $out" -ForegroundColor Green
if($VerifyNative){if($LeavePoweredMenu){Write-Host 'Native binaries: dedicated POWERED TEST MENU, tracking defaults; NOT a competition build.'}else{Write-Host 'Native binaries: normal Interface2, tracking defaults.'}}else{Write-Host 'Host checks only. Native PROS compilation still required.'}
Write-Host 'No robot upload occurred. Physical qualification and JerryIO browser import still required.'
