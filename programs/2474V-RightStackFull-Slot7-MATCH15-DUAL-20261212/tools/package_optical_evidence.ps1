$ErrorActionPreference='Stop'
$root=(Resolve-Path (Join-Path $PSScriptRoot '..')).Path
Set-Location $root
$out=Join-Path $root 'work\optical-evidence'
New-Item -ItemType Directory -Force $out|Out-Null
foreach($file in @('optical-tests.txt','optical-regressions.txt','optical-full-regressions.txt','optical-preservation.txt','ez-frozen-content-comparison.csv','alliance-builds.txt')){Copy-Item (Join-Path $root "work\$file") $out}
Copy-Item work\pinnacle\test-summary.txt $out
$hashes=Get-ChildItem src,include -Recurse -File|ForEach-Object {[pscustomobject]@{path=[IO.Path]::GetRelativePath($root,$_.FullName);sha256=(Get-FileHash $_.FullName).Hash}}
foreach($variant in Get-ChildItem work\alliance-artifacts -Directory){$hashes|Export-Csv (Join-Path $variant.FullName 'source-hashes.csv') -NoTypeInformation}
$zip=Join-Path $root 'work\2474V_Optical_Pinnacle_2026-12-03.zip'
if(Test-Path $zip){throw 'Package exists; preserve it'}
Compress-Archive -Path src,include,tests,tools,docs,firmware,static,Makefile,common.mk,project.pros,work\optical-evidence,work\alliance-artifacts -DestinationPath $zip
Add-Type -AssemblyName System.IO.Compression.FileSystem
$z=[IO.Compression.ZipFile]::OpenRead($zip)
try{$manifest=foreach($e in $z.Entries){$s=$e.Open();try{$h=[Convert]::ToHexString([Security.Cryptography.SHA256]::HashData($s))}finally{$s.Dispose()};[pscustomobject]@{path=$e.FullName;bytes=$e.Length;sha256=$h}}}finally{$z.Dispose()}
$manifest|Export-Csv work\optical-package-manifest.csv -NoTypeInformation
Get-FileHash $zip
