$ErrorActionPreference='Stop'
$root='C:\Users\vadla\Downloads\2474V-LemLib-2E'
$output='C:\Users\vadla\Documents\Codex\2026-11-25\before-making-any-changes-verify-your\outputs'
New-Item -ItemType Directory -Force $output | Out-Null
Set-Location $root
Add-Type -AssemblyName System.IO.Compression.FileSystem
$sourceZip=Join-Path $output '2474V_Pinnacle_Offline_Source_Evidence_2026-12-01.zip'
$backupZip=Join-Path $output '2474V_Pinnacle_Original_Source_Config_2026-12-01.zip'
if((Test-Path $sourceZip) -or (Test-Path $backupZip)){throw 'Do not overwrite existing deliverables'}
$files=[Collections.Generic.List[object]]::new()
function AddFile([string]$file,[string]$name){
 $item=Get-Item -LiteralPath $file
 $files.Add([pscustomobject]@{path=$name.Replace('\','/');source=$item.FullName;bytes=$item.Length;sha256=(Get-FileHash -LiteralPath $item.FullName).Hash})
}
foreach($f in Get-ChildItem -File){AddFile $f.FullName $f.Name}
foreach($dir in @('src','include','firmware','static','docs','tests','tools','vendor','archive','.vscode')){
 if(Test-Path $dir){foreach($f in Get-ChildItem -LiteralPath $dir -Recurse -File){AddFile $f.FullName ([IO.Path]::GetRelativePath($root,$f.FullName))}}
}
$backup='backups\pinnacle-offline-20261201-205407'
foreach($f in Get-ChildItem $backup -File){AddFile $f.FullName ([IO.Path]::GetRelativePath($root,$f.FullName))}
foreach($name in @('native_motion.cpp','native_output_guard.cpp')){AddFile (Join-Path $root "work\phase6e1\$name") "work/phase6e1/$name"}
$candidate=Join-Path $env:USERPROFILE 'Downloads\2474V_Development\Native_Integration'
foreach($f in Get-ChildItem $candidate -Recurse -File){AddFile $f.FullName ('evidence/native_candidate/'+[IO.Path]::GetRelativePath($candidate,$f.FullName))}
foreach($name in @('pinnacle-tests-final.txt','pinnacle-pure-final.txt','pinnacle-baseline-comparison.txt','pinnacle-preservation-final.txt','pinnacle-build-selector8-final.txt','pinnacle-build-default-final.txt','pinnacle-export-comparison.csv')){AddFile (Join-Path $root "work\$name") "evidence/$name"}
foreach($name in @('test-summary.txt','baseline-summary.txt','logger-mode-1.txt','logger-mode-9.txt','modified-original-files.txt','autons-from-backup.diff','robot_runtime-from-backup.diff')){AddFile (Join-Path $root "work\pinnacle\$name") "evidence/$name"}
$brief=Join-Path $env:USERPROFILE 'Downloads\2474V_Pinnacle_Codex_Implementation_Brief.md'
AddFile $brief 'evidence/2474V_Pinnacle_Codex_Implementation_Brief.md'
$manifest=Join-Path $output '2474V_Pinnacle_Package_Manifest.csv'
$files | Select-Object path,bytes,sha256 | Export-Csv -LiteralPath $manifest -NoTypeInformation
$z=[IO.Compression.ZipFile]::Open($sourceZip,'Create')
try{
 foreach($f in $files){[IO.Compression.ZipFileExtensions]::CreateEntryFromFile($z,$f.source,$f.path,[IO.Compression.CompressionLevel]::Optimal)|Out-Null}
 [IO.Compression.ZipFileExtensions]::CreateEntryFromFile($z,$manifest,'PACKAGE_MANIFEST.csv',[IO.Compression.CompressionLevel]::Optimal)|Out-Null
}finally{$z.Dispose()}
$expected=@{};foreach($f in $files){if($expected.ContainsKey($f.path)){throw "Duplicate path $($f.path)"};$expected[$f.path]=$f.sha256}
$expected['PACKAGE_MANIFEST.csv']=(Get-FileHash $manifest).Hash
$z=[IO.Compression.ZipFile]::OpenRead($sourceZip)
try{
 if($z.Entries.Count -ne $expected.Count){throw 'Archive coverage mismatch'}
 foreach($e in $z.Entries){$stream=$e.Open();try{$hash=[Convert]::ToHexString([Security.Cryptography.SHA256]::HashData($stream))}finally{$stream.Dispose()};if($hash -ne $expected[$e.FullName]){throw "Archive hash mismatch: $($e.FullName)"}}
}finally{$z.Dispose()}
Copy-Item -LiteralPath (Join-Path $root "$backup\original-source-config.zip") -Destination $backupZip
if((Get-FileHash $backupZip).Hash -ne (Get-FileHash (Join-Path $root "$backup\original-source-config.zip")).Hash){throw 'Backup copy mismatch'}
Copy-Item -LiteralPath (Join-Path $root "$backup\manifest.csv") -Destination (Join-Path $output '2474V_Pinnacle_Original_Manifest.csv')
Copy-Item docs\PINNACLE_CALIBRATION_AND_HANDOFF.md (Join-Path $output 'PINNACLE_CALIBRATION_AND_HANDOFF.md')
Copy-Item docs\PINNACLE_VERIFICATION_REPORT.md (Join-Path $output 'PINNACLE_VERIFICATION_REPORT.md')
$verification=[pscustomobject]@{date='2026-12-01';verified_source_entries=$expected.Count;source_zip=$sourceZip;source_bytes=(Get-Item $sourceZip).Length;source_sha256=(Get-FileHash $sourceZip).Hash;original_backup=$backupZip;backup_bytes=(Get-Item $backupZip).Length;backup_sha256=(Get-FileHash $backupZip).Hash;all_entry_hashes_match=$true;coverage_verified=$true}
$verification|ConvertTo-Json|Set-Content work\pinnacle\package-verification.json
$verification|ConvertTo-Json|Set-Content (Join-Path $output '2474V_Pinnacle_Package_Verification.json')
$verification|Format-List















