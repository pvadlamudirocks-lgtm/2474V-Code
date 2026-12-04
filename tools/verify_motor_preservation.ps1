$ErrorActionPreference='Stop'
Set-Location (Resolve-Path (Join-Path $PSScriptRoot '..')).Path
Add-Type -AssemblyName System.IO.Compression.FileSystem
$backup=(Get-Content work/motor-tolerance-backup-path.txt -Raw).Trim();$zipFile=Join-Path $backup 'pre-motor-tolerance.zip'
if((Get-FileHash $zipFile).Hash -ne '31BAE6AFC634A0C310DF748FD27207F26ADDE3343E0104F0108E69B12ABD9BFF'){throw 'Original checkpoint backup changed'}
$zip=[IO.Compression.ZipFile]::OpenRead($zipFile)
try{$reader=[IO.StreamReader]::new($zip.GetEntry('PACKAGE_MANIFEST.csv').Open());try{$rows=$reader.ReadToEnd()|ConvertFrom-Csv}finally{$reader.Dispose()}}finally{$zip.Dispose()}
$protected=@('src/chassis.cpp','src/driver_control.cpp','include/driver_heading_hold.hpp','include/robot_config.hpp','include/pinnacle_config.hpp','src/mechanisms.cpp','src/lift_control.cpp','src/autons.cpp','src/auton_commands.cpp','src/pinnacle_navigation.cpp','src/pinnacle_executor.cpp','src/rapid_calibration.cpp','include/rapid_calibration.hpp','src/pinnacle_logger.cpp','src/pinnacle_menu.cpp','src/main.cpp','include/continuity.hpp','Makefile','common.mk','project.pros')
foreach($r in $rows|Where-Object {$_.path -in $protected -or $_.path -match '^(firmware|vendor|static)/'}){if((Get-FileHash -LiteralPath $r.path).Hash -ne $r.sha256){throw "Protected source changed $($r.path)"}}
$known=@{};$changes=@();foreach($r in $rows|Where-Object {$_.path -match '^(src|include|tests|tools|docs)/'}){$known[$r.path]=$true;if(!(Test-Path $r.path)){throw "Baseline file deleted $($r.path)"};$hash=(Get-FileHash $r.path).Hash;if($hash -ne $r.sha256){$changes+=[pscustomobject]@{file=$r.path;status='modified';before=$r.sha256;after=$hash}}}
$root=(Get-Location).Path;foreach($dir in @('src','include','tests','tools','docs')){foreach($f in Get-ChildItem $dir -Recurse -File){$p=[IO.Path]::GetRelativePath($root,$f.FullName).Replace('\','/');if(!$known.ContainsKey($p)){$changes+=[pscustomobject]@{file=$p;status='new';before='';after=(Get-FileHash $f.FullName).Hash}}}}
$changes|Export-Csv work/motor-changed-files.csv -NoTypeInformation
@{backup=$zipFile;backup_sha256=(Get-FileHash $zipFile).Hash;protected=$protected;changed_files=$changes.Count;preserved=$true}|ConvertTo-Json -Depth 4|Set-Content work/motor-preservation.json
"PASS pre-motor checkpoint backup SHA and protected V8, PID/geometry/driver math/mechanism speeds, qualification gates, calibration, library/firmware; changed source/evidence files=$($changes.Count)"