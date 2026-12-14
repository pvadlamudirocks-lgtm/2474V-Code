$ErrorActionPreference='Stop'
function Get-Slots12Root {
 $root=(Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '..')).Path
 if($root -ine 'C:\Users\vadla\Downloads\2474V-Slots12-ModeFix-20261212'){throw 'Wrong mode-fix root'}
 return $root
}
function Get-Slots12Project([string]$Alliance){
 $root=Get-Slots12Root
 if($Alliance -notin @('RED','BLUE')){throw 'Only RED/BLUE are permitted'}
 $p=(Resolve-Path -LiteralPath (Join-Path $root $Alliance)).Path
 if((Get-Item -LiteralPath $p).Attributes -band [IO.FileAttributes]::ReparsePoint){throw 'Reparse project forbidden'}
 return $p
}
function Get-Slots12Sources([string]$Project){
 $files=@(foreach($d in @('src','include','firmware')){Get-ChildItem -LiteralPath (Join-Path $Project $d) -Recurse -File})
 foreach($f in @('Makefile','common.mk','project.pros','tools\build_pinnacle.ps1','..\tools\common_slots12.ps1','..\tools\build_slots12.ps1','..\tools\upload_slots12.ps1')){$files+=Get-Item -LiteralPath (Join-Path $Project $f)}
 return @($files|Sort-Object FullName -Unique|ForEach-Object {[pscustomobject]@{path=$_.FullName;sha256=(Get-FileHash -LiteralPath $_.FullName).Hash}})
}
