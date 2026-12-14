param([Parameter(Mandatory=$true)][ValidateSet('RED','BLUE')][string]$Alliance)
$ErrorActionPreference='Stop'
. (Join-Path $PSScriptRoot 'common_slots12.ps1')
$root=Get-Slots12Root;$project=Get-Slots12Project $Alliance
$id=if($Alliance -eq 'RED'){1}else{2};$name="2474V $Alliance MATCH"
$cfg=Get-Content -LiteralPath (Join-Path $project 'project.pros') -Raw|ConvertFrom-Json
if($cfg.'py/state'.upload_options.slot -ne $id){throw 'Colour/slot metadata mismatch'}
$before=Get-Slots12Sources $project
& (Join-Path $project 'tools\build_pinnacle.ps1') -Clean -Interface 2 -Calibration 0 -Alliance $id -TrackingGeometry 1 -PoweredMenu 0
if($LASTEXITCODE){throw 'Native PROS build failed'}
$after=Get-Slots12Sources $project
if(($before|ConvertTo-Json -Compress) -cne ($after|ConvertTo-Json -Compress)){throw 'Source changed during build'}
$out=Join-Path $root ('artifacts\'+$Alliance);New-Item -ItemType Directory -Path $out -Force|Out-Null
$bins=@{}
foreach($file in @('hot.package.bin','cold.package.bin','hot.package.elf')){
 $p=Join-Path $project ('bin\'+$file);$bins[$file]=(Get-FileHash -LiteralPath $p).Hash
 Copy-Item -LiteralPath $p -Destination (Join-Path $out $file) -Force
}
@{alliance=$Alliance;alliance_id=$id;slot=$id;program=$name;interface=2;calibration=0;tracking_geometry=1;powered_menu=0;deadline_ms=15000;reserve_ms=350;sources=$after;binaries=$bins;uploaded=$false}|ConvertTo-Json -Depth 6|Set-Content -LiteralPath (Join-Path $out 'build.json') -Encoding utf8
Write-Host "PASS native $Alliance build; slot$id; original route preserved; 15s; no upload"
