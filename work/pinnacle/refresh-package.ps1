$ErrorActionPreference='Stop'
$root='C:\Users\vadla\Downloads\2474V-LemLib-2E'
$output='C:\Users\vadla\Documents\Codex\2026-11-25\before-making-any-changes-verify-your\outputs'
Set-Location $root
Add-Type -AssemblyName System.IO.Compression.FileSystem
$manifest=Join-Path $output '2474V_Pinnacle_Package_Manifest.csv'
$zip=Join-Path $output '2474V_Pinnacle_Offline_Source_Evidence_2026-12-01.zip'
$rows=Import-Csv $manifest
$z=[IO.Compression.ZipFile]::Open($zip,'Update')
try{
 foreach($row in $rows){
  if($row.path.StartsWith('evidence/native_candidate/')){$file=Join-Path $env:USERPROFILE ('Downloads/2474V_Development/Native_Integration/'+$row.path.Substring(26))}
  elseif($row.path -eq 'evidence/2474V_Pinnacle_Codex_Implementation_Brief.md'){$file=Join-Path $env:USERPROFILE 'Downloads/2474V_Pinnacle_Codex_Implementation_Brief.md'}
  elseif($row.path.StartsWith('evidence/')){$name=$row.path.Substring(9);$file=Join-Path $root "work/$name";if(!(Test-Path $file)){$file=Join-Path $root "work/pinnacle/$name"}}
  else{$file=Join-Path $root $row.path}
  $hash=(Get-FileHash -LiteralPath $file).Hash
  if($hash -ne $row.sha256){$entry=$z.GetEntry($row.path);$entry.Delete();[IO.Compression.ZipFileExtensions]::CreateEntryFromFile($z,$file,$row.path,[IO.Compression.CompressionLevel]::Optimal)|Out-Null;$row.sha256=$hash;$row.bytes=(Get-Item $file).Length}
 }
 $rows|Export-Csv $manifest -NoTypeInformation
 $z.GetEntry('PACKAGE_MANIFEST.csv').Delete()
 [IO.Compression.ZipFileExtensions]::CreateEntryFromFile($z,$manifest,'PACKAGE_MANIFEST.csv',[IO.Compression.CompressionLevel]::Optimal)|Out-Null
}finally{$z.Dispose()}
$expected=@{};foreach($row in $rows){$expected[$row.path]=$row.sha256};$expected['PACKAGE_MANIFEST.csv']=(Get-FileHash $manifest).Hash
$z=[IO.Compression.ZipFile]::OpenRead($zip)
try{
 if($z.Entries.Count -ne $expected.Count){throw 'Coverage mismatch'}
 foreach($e in $z.Entries){$stream=$e.Open();try{$hash=[Convert]::ToHexString([Security.Cryptography.SHA256]::HashData($stream))}finally{$stream.Dispose()};if($hash -ne $expected[$e.FullName]){throw "Hash mismatch $($e.FullName)"}}
}finally{$z.Dispose()}
Copy-Item docs\PINNACLE_VERIFICATION_REPORT.md (Join-Path $output 'PINNACLE_VERIFICATION_REPORT.md') -Force
Copy-Item docs\PINNACLE_CALIBRATION_AND_HANDOFF.md (Join-Path $output 'PINNACLE_CALIBRATION_AND_HANDOFF.md') -Force
$v=Get-Content work\pinnacle\package-verification.json -Raw|ConvertFrom-Json
$v.source_bytes=(Get-Item $zip).Length;$v.source_sha256=(Get-FileHash $zip).Hash
$v|ConvertTo-Json|Set-Content work\pinnacle\package-verification.json
$v|ConvertTo-Json|Set-Content (Join-Path $output '2474V_Pinnacle_Package_Verification.json')
$v|Format-List
