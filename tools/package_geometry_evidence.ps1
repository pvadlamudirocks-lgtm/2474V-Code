$ErrorActionPreference='Stop'
$root=(Resolve-Path (Join-Path $PSScriptRoot '..')).Path
Set-Location $root
$out=Join-Path $root 'work\geometry-evidence'
New-Item -ItemType Directory -Force $out|Out-Null
foreach($name in @('geometry-focused.txt','geometry-optical.txt','geometry-regressions-final.txt','geometry-native-builds.txt','geometry-red-final.txt','geometry-preservation.txt')){Copy-Item (Join-Path $root "work\$name") $out}
Copy-Item work\pinnacle\test-summary.txt $out
Copy-Item work\pinnacle\menu-test.log $out
$zip=Join-Path $root 'work\2474V_Geometry_Shadow_Preload_2026-12-03.zip'
if(Test-Path $zip){throw 'Preserve existing package; choose a new name'}
Compress-Archive -Path src,include,tests,tools,docs,firmware,static,Makefile,common.mk,project.pros,work\geometry-evidence,work\alliance-artifacts,backups\geometry-shadow-2026-12-03 -DestinationPath $zip
Add-Type -AssemblyName System.IO.Compression.FileSystem
$archive=[IO.Compression.ZipFile]::OpenRead($zip)
try{
 $manifest=foreach($entry in $archive.Entries){$stream=$entry.Open();try{$hash=[Convert]::ToHexString([Security.Cryptography.SHA256]::HashData($stream))}finally{$stream.Dispose()};[pscustomobject]@{path=$entry.FullName;bytes=$entry.Length;sha256=$hash}}
 foreach($dir in @('src','include','tests','tools','docs','firmware')){
  $expected=@(Get-ChildItem $dir -Recurse -File).Count
  $entries=@($manifest|Where-Object {$_.path.Replace('\','/').StartsWith($dir+'/') -and !$_.path.EndsWith('/') -and !$_.path.EndsWith('\')})
  if($expected -ne $entries.Count){throw "Coverage mismatch $dir"}
  foreach($entry in $entries){if((Get-FileHash (Join-Path $root $entry.path)).Hash -ne $entry.sha256){throw "Hash mismatch $($entry.path)"}}
  Write-Output "PASS $dir archive coverage/hashes $expected"
 }
}finally{$archive.Dispose()}
$manifest|Export-Csv work\geometry-package-manifest.csv -NoTypeInformation
Get-FileHash $zip
