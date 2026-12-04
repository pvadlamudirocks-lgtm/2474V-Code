$ErrorActionPreference='Stop'
$root=(Resolve-Path (Join-Path $PSScriptRoot '..')).Path
Set-Location $root
Add-Type -AssemblyName System.IO.Compression.FileSystem
$backup=(Get-Content work/rapid-backup-path.txt -Raw).Trim()
$zip=[IO.Compression.ZipFile]::OpenRead((Join-Path $backup 'source.zip'))
$count=0
try {
 foreach($r in Import-Csv (Join-Path $backup 'manifest.csv')) {
  $entry=$zip.GetEntry($r.path.Replace('\','/'));if(!$entry){$entry=$zip.GetEntry($r.path)};if(!$entry){throw "Missing backup entry $($r.path)"}
  $stream=$entry.Open();$sha=[Security.Cryptography.SHA256]::Create()
  try{$hash=[Convert]::ToHexString($sha.ComputeHash($stream))}finally{$stream.Dispose();$sha.Dispose()}
  if($hash -ne $r.sha256 -or $entry.Length -ne [long]$r.bytes){throw "Backup mismatch $($r.path)"};$count++
 }
}finally{$zip.Dispose()}
"PASS original backup entries=$count SHA256=$((Get-FileHash (Join-Path $backup 'source.zip')).Hash)" | Set-Content work/rapid-backup-verification.txt