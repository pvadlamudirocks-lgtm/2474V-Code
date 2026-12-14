param([Parameter(Mandatory=$true)][ValidateSet('RED','BLUE')][string]$Alliance,[Parameter(Mandatory=$true)][ValidatePattern('^COM[1-9][0-9]*$')][string]$Port,[ValidateSet(1,2)][int]$Slot=0,[switch]$Deploy)
$ErrorActionPreference='Stop'
. (Join-Path $PSScriptRoot 'common_slots12.ps1')
$root=Get-Slots12Root;$project=Get-Slots12Project $Alliance
$id=if($Alliance -eq 'RED'){1}else{2}
if($Slot -ne $id){throw 'Explicit slot must match RED1/BLUE2; Slots3-8 forbidden'}
$r=Get-Content -LiteralPath (Join-Path $root ('artifacts\'+$Alliance+'\build.json')) -Raw|ConvertFrom-Json
if($r.alliance -ne $Alliance -or $r.alliance_id -ne $id -or $r.slot -ne $id -or $r.deadline_ms -ne 15000 -or $r.interface -ne 2 -or $r.calibration -ne 0 -or $r.tracking_geometry -ne 1 -or $r.powered_menu -ne 0 -or $r.program -ne "2474V $Alliance MATCH"){throw 'Build configuration mismatch'}
$cfg=Get-Content -LiteralPath (Join-Path $project 'project.pros') -Raw|ConvertFrom-Json
if($cfg.'py/state'.upload_options.slot -ne $id){throw 'Metadata slot mismatch'}
$now=Get-Slots12Sources $project
if($now.Count -ne $r.sources.Count){throw 'Source inventory changed'}
for($i=0;$i -lt $now.Count;$i++){if($now[$i].path -cne $r.sources[$i].path -or $now[$i].sha256 -ne $r.sources[$i].sha256){throw "Source changed since build: $($now[$i].path)"}}
foreach($file in @('hot.package.bin','cold.package.bin')){if((Get-FileHash -LiteralPath (Join-Path $project ('bin\'+$file))).Hash -ne $r.binaries.$file){throw 'Binary changed since build'}}
Set-Location -LiteralPath $project
$pros=Join-Path $env:USERPROFILE 'AppData\Roaming\Code\User\globalStorage\sigbots.pros\install\pros-cli-windows\pros.exe'
Write-Host "VERIFIED $Alliance SLOT$id ONLY: $project"
if(!$Deploy){Write-Host "DRY RUN: pros upload . $Port --slot $id --name '$($r.program)' --after none";return}
& $pros upload . $Port --slot $id --name $r.program --after none
if($LASTEXITCODE){throw 'Upload failed'}
