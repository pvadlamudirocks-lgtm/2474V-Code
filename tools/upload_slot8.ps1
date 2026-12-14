param([ValidateSet(8)][int]$Slot=8,[Parameter(Mandatory=$true)][ValidatePattern('^COM[1-9][0-9]*$')][string]$Port,[switch]$Deploy)
$ErrorActionPreference='Stop'
. (Join-Path $PSScriptRoot 'slot8_common.ps1')
$root=Assert-Slot8Root
Set-Location -LiteralPath $root
$record=Get-Content -LiteralPath (Join-Path $root 'work\batch01\current-build.json') -Raw|ConvertFrom-Json
if($Slot -ne 8 -or $record.slot -ne 8 -or $record.alliance -ne 1 -or $record.interface -ne 2 -or $record.calibration -ne 0 -or $record.powered_menu -ne 0){throw 'Unapproved experimental configuration'}
$sources=Get-Slot8Sources $root
if($sources.Count -ne $record.sources.Count){throw 'Source inventory changed since build'}
for($i=0;$i -lt $sources.Count;$i++){
    if($sources[$i].path -cne $record.sources[$i].path -or $sources[$i].sha256 -ne $record.sources[$i].sha256){throw "Source changed since build: $($sources[$i].path)"}
}
foreach($name in @('hot.package.bin','cold.package.bin')){
    if((Get-FileHash -LiteralPath (Join-Path $root ('bin\'+$name))).Hash -ne $record.binaries.$name){throw "Binary changed: $name"}
}
$pros=Join-Path $env:USERPROFILE 'AppData\Roaming\Code\User\globalStorage\sigbots.pros\install\pros-cli-windows\pros.exe'
if($record.profile -notin @('match','development','curve') -or $record.preload_variant -ne $(if($record.profile -eq 'curve'){1}else{0})){throw 'Unapproved preload variant'}
$name=if($record.profile -eq 'match'){'2474V EXP MATCH'}elseif($record.profile -eq 'curve'){'2474V EXP CURVE'}else{'2474V EXP DEV60'}
Write-Host "VERIFIED: $root; $($record.profile); SLOT8 ONLY. Slots1-7 untouched."
if(!$Deploy){Write-Host "DRY RUN: pros upload . $Port --slot 8 --name '$name' --after none";return}
& $pros upload . $Port --slot 8 --name $name --after none
if($LASTEXITCODE){throw 'Slot8 upload failed; do not rerun installers or alter another slot'}
