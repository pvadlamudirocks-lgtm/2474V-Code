$ErrorActionPreference='Stop'
$root=(Resolve-Path (Join-Path $PSScriptRoot '..')).Path
Set-Location $root
$revision=git rev-parse HEAD
$sourceHashes=Get-ChildItem src,include -Recurse -File|ForEach-Object {@{file=[IO.Path]::GetRelativePath($root,$_.FullName);sha256=(Get-FileHash $_.FullName).Hash}}
foreach($variant in @(@('red',1,8),@('blue',2,8),@('calibration',0,9),@('fallback',0,2))){
 & .\tools\build_pinnacle.ps1 -Clean -Alliance $variant[1] -Interface $variant[2]
 if($LASTEXITCODE){throw 'Native build failed'}
 $out=Join-Path $root ('work\alliance-artifacts\'+$variant[0]);New-Item -ItemType Directory -Force $out|Out-Null
 Copy-Item bin\*.bin $out
 $files=Get-ChildItem $out -Filter '*.bin'|ForEach-Object {@{file=$_.Name;sha256=(Get-FileHash $_.FullName).Hash}}
 @{alliance=$variant[0];interface=$variant[2];revision=$revision;automatic_qualified=$false;files=$files;source=$sourceHashes}|ConvertTo-Json -Depth 5|Set-Content (Join-Path $out 'manifest.json')
}
