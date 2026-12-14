param([string]$Destination='C:\Users\vadla\Documents\Codex\2026-11-25\before-making-any-changes-verify-your\outputs')
$ErrorActionPreference='Stop'
$root=(Resolve-Path (Join-Path $PSScriptRoot '..')).Path
Set-Location $root
Add-Type -AssemblyName System.IO.Compression.FileSystem
New-Item -ItemType Directory -Force $Destination|Out-Null
$stamp=Get-Date -Format yyyyMMdd-HHmmss
$target=Join-Path $Destination ('2474V_Match_Continuity_Audit_'+$stamp+'.zip')
if(Test-Path $target){throw 'Package exists'}
$entries=@{}
function AddFile($file,$relative){if($relative -match '(^|/)(\.env|credentials|tokens?)(\.|/|$)|\.(pem|key)$'){throw "Review sensitive file $relative"};$script:entries[$relative.Replace('\','/')]=(Resolve-Path -LiteralPath $file).Path}
Get-ChildItem -File|ForEach-Object {AddFile $_.FullName $_.Name}
foreach($dir in @('.vscode','src','include','tests','tools','docs','firmware','static','vendor','archive','evidence')){if(Test-Path $dir){Get-ChildItem $dir -Recurse -File|ForEach-Object {AddFile $_.FullName ([IO.Path]::GetRelativePath($root,$_.FullName))}}}
Get-ChildItem work -File|Where-Object {$_.Extension -in '.txt','.json','.csv','.log'}|ForEach-Object {AddFile $_.FullName ('work/'+$_.Name)}
foreach($dir in @('work/alliance-artifacts','work/phase6e1','work/diagnostics','work/pinnacle','work/continuity')){if(Test-Path $dir){Get-ChildItem $dir -File|Where-Object {$_.Extension -in '.txt','.json','.csv','.log','.cpp','.hpp','.h','.ps1'}|ForEach-Object {AddFile $_.FullName ([IO.Path]::GetRelativePath($root,$_.FullName))}}}
Get-ChildItem work/alliance-artifacts -Recurse -File|ForEach-Object {AddFile $_.FullName ([IO.Path]::GetRelativePath($root,$_.FullName))}
$backup=(Get-Content work/rapid-backup-path.txt -Raw).Trim()
Get-ChildItem $backup -File|ForEach-Object {AddFile $_.FullName ('backups/'+(Split-Path $backup -Leaf)+'/'+$_.Name)}
$continuityBackup=(Get-Content work/continuity-backup-path.txt -Raw).Trim()
Get-ChildItem $continuityBackup -File|ForEach-Object {AddFile $_.FullName ('backups/'+(Split-Path $continuityBackup -Leaf)+'/'+$_.Name)}
$candidate=Join-Path $env:USERPROFILE 'Downloads/2474V_Development/Native_Integration'
if(Test-Path $candidate){foreach($dir in @('src','include','tests')){Get-ChildItem (Join-Path $candidate $dir) -Recurse -File|Where-Object {$_.Extension -in '.cpp','.hpp','.h'}|ForEach-Object {AddFile $_.FullName ('evidence/native_candidate/'+[IO.Path]::GetRelativePath($candidate,$_.FullName))}}}
$manifest=foreach($name in ($entries.Keys|Sort-Object)){[pscustomobject]@{path=$name;bytes=(Get-Item -LiteralPath $entries[$name]).Length;sha256=(Get-FileHash -LiteralPath $entries[$name]).Hash}}
$csv=$manifest|ConvertTo-Csv -NoTypeInformation
$zip=[IO.Compression.ZipFile]::Open($target,[IO.Compression.ZipArchiveMode]::Create)
try{foreach($row in $manifest){[IO.Compression.ZipFileExtensions]::CreateEntryFromFile($zip,$entries[$row.path],$row.path,[IO.Compression.CompressionLevel]::Optimal)|Out-Null};$entry=$zip.CreateEntry('PACKAGE_MANIFEST.csv');$writer=[IO.StreamWriter]::new($entry.Open());try{$writer.Write(($csv -join "`r`n"))}finally{$writer.Dispose()}}finally{$zip.Dispose()}
$zip=[IO.Compression.ZipFile]::OpenRead($target)
try{foreach($row in $manifest){$entry=$zip.GetEntry($row.path);if(!$entry -or $entry.Length -ne $row.bytes){throw "Coverage failure $($row.path)"};$stream=$entry.Open();$sha=[Security.Cryptography.SHA256]::Create();try{$hash=[Convert]::ToHexString($sha.ComputeHash($stream))}finally{$stream.Dispose();$sha.Dispose()};if($hash -ne $row.sha256){throw "Integrity failure $($row.path)"}}}finally{$zip.Dispose()}
$manifest|Export-Csv (Join-Path $Destination 'CONTINUITY_PACKAGE_MANIFEST.csv') -NoTypeInformation
$result=[ordered]@{archive=$target;files=$manifest.Count;bytes=(Get-Item $target).Length;sha256=(Get-FileHash $target).Hash;verified=$true;excluded='Git metadata; other historical recursive backups; compiler/cache; generated objects and test executables. Original rapid source ZIP, pre-audit continuity project ZIP and selected native binary variants included.'}
$result|ConvertTo-Json|Set-Content (Join-Path $Destination 'CONTINUITY_PACKAGE_VERIFICATION.json')
$result|ConvertTo-Json|Set-Content work/continuity-package-verification.json
$result|ConvertTo-Json