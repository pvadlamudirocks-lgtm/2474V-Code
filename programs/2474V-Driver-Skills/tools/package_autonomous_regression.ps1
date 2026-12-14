$ErrorActionPreference='Stop'
$root=(Get-Location).Path
$out=(Get-Content work/autonomous-regression/output-path.txt).Trim()
Add-Type -AssemblyName System.IO.Compression.FileSystem
$zip=[IO.Compression.ZipFile]::OpenRead((Join-Path $out 'pre-change-project.zip'))
$rows=Import-Csv (Join-Path $out 'pre-change-manifest.csv')
$changed=@();$verified=0
$baseline=Join-Path $root 'work/autonomous-regression/baseline'
foreach($r in $rows){
 $e=$zip.GetEntry($r.file);if(!$e){throw "Missing backup entry $($r.file)"}
 $s=$e.Open();$sha=[Security.Cryptography.SHA256]::Create();$h=[Convert]::ToHexString($sha.ComputeHash($s));$s.Dispose();$sha.Dispose()
 if($h -ne $r.sha256 -or $e.Length -ne [long]$r.bytes){throw "Backup mismatch $($r.file)"};$verified++
 if($r.file -match '^(src/|include/|firmware/)' -or $r.file -eq 'project.pros'){
  $p=Join-Path $root $r.file
  if(!(Test-Path -LiteralPath $p) -or (Get-FileHash -LiteralPath $p).Hash -ne $h){
   $changed+=$r.file
   $dest=Join-Path $baseline $r.file;New-Item -ItemType Directory -Force (Split-Path $dest)|Out-Null
   [IO.Compression.ZipFileExtensions]::ExtractToFile($e,$dest,$true)
  }
 }
}
$zip.Dispose()
$allowed=@('src/main.cpp','src/autons.cpp','src/robot_runtime.cpp','include/autons.hpp','project.pros')
if(@($changed|Where-Object {$_ -notin $allowed}).Count){throw "Unexpected protected changes: $changed"}
$ez=Import-Csv backups/urgent-driver-20261204-162404/ez-reference-before.csv
$ezDifferences=@();foreach($r in $ez){if((Get-FileHash -LiteralPath (Join-Path 'C:\Users\vadla\Downloads\2474V Startup Recovery' $r.file)).Hash -ne $r.sha256){$ezDifferences+=$r.file}}
$ezDifferences|Set-Content docs/autonomous-regression/EZ_DIFFERENCES_FROM_DEC4.txt
$build=Get-Content work/autonomous-regression/competition-build/manifest.json -Raw|ConvertFrom-Json
foreach($r in $build.source){if((Get-FileHash -LiteralPath $r.file).Hash -ne $r.sha256){throw "Post-build source differs $($r.file)"}}
foreach($r in $build.binaries){if((Get-FileHash -LiteralPath (Join-Path 'work/autonomous-regression/competition-build' $r.file)).Hash -ne $r.sha256){throw 'Binary mismatch'}}
[ordered]@{backup_entries_verified=$verified;changed_production_files=$changed;unchanged_protected_scope='Every other backed-up src/include/firmware file';ez_reference_comparison_count=$ez.Count;ez_reference_differences_from_older_Dec4_snapshot=$ezDifferences;compiled_source_hashes_verified=$build.source.Count;compiled_binaries_verified=$build.binaries.Count;slot=3;program='2474V';uploaded=$false}|ConvertTo-Json -Depth 5|Set-Content docs/autonomous-regression/VERIFICATION.json
$changed|ForEach-Object {[pscustomobject]@{file=$_;before=(Get-FileHash -LiteralPath (Join-Path $baseline $_)).Hash;after=(Get-FileHash -LiteralPath $_).Hash}}|Export-Csv docs/autonomous-regression/CHANGED_FILES.csv -NoTypeInformation
'VERIFIED backup, protected files, original EZ, compiled sources and binaries'

# Package only bounded source/evidence, never recursive caches or backup archives.
function Write-VerifiedZip([string]$Name,[object[]]$Items){
 $path=Join-Path $out $Name
 if(Test-Path -LiteralPath $path){throw "Refusing to overwrite $path"}
 $archive=[IO.Compression.ZipFile]::Open($path,[IO.Compression.ZipArchiveMode]::Create)
 $manifest=@()
 try{foreach($i in $Items){
  [IO.Compression.ZipFileExtensions]::CreateEntryFromFile($archive,$i.source,$i.entry,[IO.Compression.CompressionLevel]::Optimal)|Out-Null
  $manifest += [pscustomobject]@{file=$i.entry;bytes=(Get-Item -LiteralPath $i.source).Length;sha256=(Get-FileHash -LiteralPath $i.source).Hash}
 }}finally{$archive.Dispose()}
 $archive=[IO.Compression.ZipFile]::OpenRead($path)
 try{foreach($r in $manifest){$e=$archive.GetEntry($r.file);$stream=$e.Open();$sha=[Security.Cryptography.SHA256]::Create();$hash=[Convert]::ToHexString($sha.ComputeHash($stream));$stream.Dispose();$sha.Dispose();if($hash -ne $r.sha256 -or $e.Length -ne $r.bytes){throw "Archive verification failed: $Name $($r.file)"}}}finally{$archive.Dispose()}
 $manifest|Export-Csv (Join-Path $out ($Name+'.manifest.csv')) -NoTypeInformation
 [pscustomobject]@{archive=$Name;files=$manifest.Count;bytes=(Get-Item -LiteralPath $path).Length;sha256=(Get-FileHash -LiteralPath $path).Hash}
}
$all=@()
$changes=Import-Csv docs/autonomous-regression/CHANGED_FILES.csv
$all+=Write-VerifiedZip 'modified-source.zip' @($changes|ForEach-Object {[pscustomobject]@{source=(Join-Path $root $_.file);entry=$_.file}})
$all+=Write-VerifiedZip 'rollback.zip' @($changes|ForEach-Object {[pscustomobject]@{source=(Join-Path $baseline $_.file);entry=$_.file}})
$sourcePaths=@($rows.file|Where-Object {Test-Path -LiteralPath (Join-Path $root $_)})
foreach($folder in @('src','include','firmware','docs','tests','tools')){
 $sourcePaths+=Get-ChildItem -LiteralPath $folder -Recurse -File|ForEach-Object {[IO.Path]::GetRelativePath($root,$_.FullName).Replace('\','/')}
}
$sourcePaths=@($sourcePaths|Where-Object {$_ -notmatch '(^|/)(\.git|node_modules|__pycache__|pros-state|bin|backups)(/|$)' -and $_ -notmatch '\.(zip|exe|o|d|pyc)$'}|Sort-Object -Unique)
$all+=Write-VerifiedZip 'final-source-snapshot.zip' @($sourcePaths|ForEach-Object {[pscustomobject]@{source=(Join-Path $root $_);entry=$_}})
$evPaths=@(Get-ChildItem docs/autonomous-regression -File|ForEach-Object {$_.FullName})
$evPaths+=Get-ChildItem work/autonomous-regression -Recurse -File|Where-Object {$_.FullName -notmatch '[\\/]mode-probe[\\/]' -and $_.Extension -notin @('.exe','.cjs') }|ForEach-Object {$_.FullName}
$evPaths+=@('tools/test_autonomous_regression.ps1','tools/extract_autonomous_regression.cjs','tools/audit_autonomous_history.cjs','tools/build_autonomous_mode_probe.ps1','tools/package_autonomous_regression.ps1','tests/autonomous_dispatch_regression_test.cpp','tests/autonomous_entry_regression_test.cpp')|ForEach-Object {Join-Path $root $_}
$all+=Write-VerifiedZip 'verification-evidence.zip' @($evPaths|Sort-Object -Unique|ForEach-Object {[pscustomobject]@{source=$_;entry=[IO.Path]::GetRelativePath($root,$_).Replace('\','/')}})
$probe=Join-Path $root 'work/autonomous-regression/mode-probe'
$probeFiles=Get-ChildItem -LiteralPath $probe -Recurse -File|Where-Object {
 $r=[IO.Path]::GetRelativePath($probe,$_.FullName).Replace('\','/')
 $r -notmatch '^work/' -and ($r -notmatch '^bin/' -or $r -match '^bin/(hot|cold)\.package\.(bin|elf)$') -and $_.Extension -notin @('.o','.d','.log')
}
$all+=Write-VerifiedZip 'nonmoving-mode-probe.zip' @($probeFiles|ForEach-Object {[pscustomobject]@{source=$_.FullName;entry=[IO.Path]::GetRelativePath($probe,$_.FullName).Replace('\','/')}})
$all|ConvertTo-Json -Depth 5|Set-Content (Join-Path $out 'DELIVERABLES_SHA256.json')
Copy-Item docs/autonomous-regression/REPORT.md (Join-Path $out 'REPORT.md')
Copy-Item docs/autonomous-regression/COMMANDS.md (Join-Path $out 'COMMANDS.md')
Copy-Item docs/autonomous-regression/HANDOFF.md (Join-Path $out 'HANDOFF.md')
Copy-Item work/autonomous-regression/competition-build/manifest.json (Join-Path $out 'COMPILED_SOURCE_AND_BINARIES.json')
$all|Format-Table archive,files,bytes
