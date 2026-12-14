$ErrorActionPreference='Stop'
Set-Location (Resolve-Path (Join-Path $PSScriptRoot '..')).Path
$root=(Get-Location).Path
Add-Type -AssemblyName System.IO.Compression.FileSystem
$backup=(Get-Content work/continuity-backup-path.txt -Raw).Trim()
$baseline=Import-Csv (Join-Path $backup 'manifest.csv')
$archive=[IO.Compression.ZipFile]::OpenRead((Join-Path $backup 'project.zip'))
$rapid='C:\Users\vadla\Documents\Codex\2026-11-25\before-making-any-changes-verify-your\outputs\2474V_Rapid_Calibration_Dashboard_20261203-194436.zip'
if((Get-FileHash $rapid).Hash -ne 'D5E149021F94FC7FBA023FEF01F9346140AAA9217C4D0F6B3288EBD4FF1D1457'){throw 'Rapid package hash mismatch'}
$old=[IO.Compression.ZipFile]::OpenRead($rapid)
function EntryHash($entry){if(!$entry){throw 'Missing archive entry'};$stream=$entry.Open();$sha=[Security.Cryptography.SHA256]::Create();try{return [Convert]::ToHexString($sha.ComputeHash($stream))}finally{$stream.Dispose();$sha.Dispose()}}
$count=0;$rapidCount=0
try{
 foreach($r in $baseline){$entry=$archive.GetEntry($r.path);if($entry.Length -ne [long]$r.bytes -or (EntryHash $entry) -ne $r.sha256){throw "Backup mismatch $($r.path)"};$count++
  if($r.path -match '^(src|include|tests|tools|docs)/'){$prior=$old.GetEntry($r.path);if(!$prior){$prior=$old.GetEntry($r.path.Replace('/','\'))};if(!$prior -or (EntryHash $prior) -ne $r.sha256){throw "Pre-edit rapid package discrepancy $($r.path)"};$rapidCount++}
 }
}finally{$archive.Dispose();$old.Dispose()}
$protected=@('src/chassis.cpp','src/driver_control.cpp','include/driver_heading_hold.hpp','include/robot_config.hpp','include/pinnacle_config.hpp','src/mechanisms.cpp','src/lift_control.cpp','src/autons.cpp','src/auton_commands.cpp','src/pinnacle_navigation.cpp','src/rapid_calibration.cpp','include/rapid_calibration.hpp','src/pinnacle_logger.cpp','src/pinnacle_menu.cpp','Makefile','common.mk','project.pros')
foreach($r in $baseline|Where-Object {$_.path -in $protected -or $_.path -match '^(firmware|vendor|static)/'}){if((Get-FileHash -LiteralPath $r.path).Hash -ne $r.sha256){throw "Protected source changed $($r.path)"}}
$changes=foreach($r in $baseline){if(Test-Path -LiteralPath $r.path){$now=(Get-FileHash -LiteralPath $r.path).Hash;if($now -ne $r.sha256){[pscustomobject]@{file=$r.path;status='modified';before_sha256=$r.sha256;after_sha256=$now}}}else{throw "Deleted baseline file $($r.path)"}}
$known=@{};foreach($r in $baseline){$known[$r.path]=$true}
foreach($dir in @('src','include','tests','tools','docs')){foreach($f in Get-ChildItem $dir -File -Recurse){$path=[IO.Path]::GetRelativePath($root,$f.FullName).Replace('\','/');if(!$known.ContainsKey($path)){$changes+= [pscustomobject]@{file=$path;status='new';before_sha256='';after_sha256=(Get-FileHash $f.FullName).Hash}}}}
$changes|Export-Csv work/continuity-changed-files.csv -NoTypeInformation
@{verified_backup_entries=$count;rapid_source_entries_matched=$rapidCount;protected=$protected;backup=$backup;backup_sha256=(Get-FileHash (Join-Path $backup 'project.zip')).Hash;rapid_sha256=(Get-FileHash $rapid).Hash;changed_files=$changes.Count}|ConvertTo-Json -Depth 4|Set-Content work/continuity-preservation.json
"PASS backup $count entries; pre-edit rapid source match $rapidCount; protected tuning, V8, driver math, geometry, calibration, firmware and library hashes unchanged. Changes=$($changes.Count)"