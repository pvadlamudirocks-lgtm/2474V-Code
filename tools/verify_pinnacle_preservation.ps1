$ErrorActionPreference='Stop'
$root=(Resolve-Path (Join-Path $PSScriptRoot '..')).Path
Set-Location $root
$manifest=Import-Csv backups\pinnacle-offline-20261201-205407\manifest.csv
$allowed=@('src/robot_runtime.cpp','src/autons.cpp')
$changed=@()
foreach($entry in $manifest){
 $relative=$entry.path.Replace('\','/')
 if(!(Test-Path -LiteralPath $relative)){throw "Original file missing: $relative"}
 if((Get-FileHash -LiteralPath $relative).Hash -ne $entry.sha256){
  $changed+=$relative
  if($relative -notin $allowed){throw "Unexpected change to original file: $relative"}
 }
}
# Undo just the additive integration in memory and compare original text.
$baseline=Join-Path $root 'work\pinnacle\baseline'
if(!(Test-Path $baseline)){throw 'Run baseline comparison first'}
function Section([string]$text,[string]$first,[string]$last){
 $a=$text.IndexOf($first);$b=$text.IndexOf($last,$a)
 if($a -lt 0 -or $b -lt 0){throw "Missing protected section $first"}
 $text.Substring($a,$b-$a).Replace("`r`n","`n")
}
$runtime=[IO.File]::ReadAllText((Join-Path $root 'src\robot_runtime.cpp'))
$oldRuntime=[IO.File]::ReadAllText((Join-Path $baseline 'src\robot_runtime.cpp'))
foreach($bounds in @(
 @('bool native_health(', '// Keyboard input'),
 @('static void run_lift_timing_test_impl','void finish_autonomous()'),
 @('void runLiftDriveOverlapDiagnostic()', 'void runRecordedPreload(')
)){
 if((Section $runtime $bounds[0] $bounds[1]) -cne (Section $oldRuntime $bounds[0] $bounds[1])){throw "Protected runtime section changed: $($bounds[0])"}
}
$autons=[IO.File]::ReadAllText((Join-Path $root 'src\autons.cpp'))
$oldAutons=[IO.File]::ReadAllText((Join-Path $baseline 'src\autons.cpp'))
if((Section $autons 'void pinnacle_commands() {' 'void run_selected() {') -cne (Section $oldAutons 'void pinnacle_commands() {' 'void run_selected() {')){throw 'Existing route implementations changed'}
if(!$autons.Contains("#define VALKYRIE_AUTON_COMMAND_INTERFACE 2")){throw 'Default selector changed'}
$changed | Set-Content work\pinnacle\modified-original-files.txt
"PASS original manifest $($manifest.Count) files: only additive integration in $($changed -join ', ')"
'PASS existing route implementations, V8 runner, native health and overlap diagnostic preserved'
'PASS driver files, main.cpp, chassis.cpp, PID, odometry, mechanisms, firmware/LemLib.a and dependency files byte-identical'
