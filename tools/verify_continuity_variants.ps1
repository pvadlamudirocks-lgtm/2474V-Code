$ErrorActionPreference='Stop'
Set-Location (Resolve-Path (Join-Path $PSScriptRoot '..')).Path
$result=foreach($name in @('red','blue','calibration','fallback')){
 $dir=Join-Path 'work/alliance-artifacts' $name;$m=Get-Content (Join-Path $dir 'manifest.json') -Raw|ConvertFrom-Json
 foreach($f in $m.source){if((Get-FileHash -LiteralPath $f.file).Hash -ne $f.sha256){throw "Source mismatch $name $($f.file)"}}
 foreach($f in $m.files){if((Get-FileHash -LiteralPath (Join-Path $dir $f.file)).Hash -ne $f.sha256){throw "Binary mismatch $name $($f.file)"}}
 if($m.automatic_qualified){throw 'Unexpected Optical qualification'}
 [pscustomobject]@{variant=$name;interface=$m.interface;files=$m.files.Count;source_files=$m.source.Count;current_source_match=$true;binary_match=$true;manifest=(Resolve-Path (Join-Path $dir 'manifest.json')).Path}
}
$result|ConvertTo-Json -Depth 4|Set-Content work/continuity-variant-verification.json
$result|Format-Table