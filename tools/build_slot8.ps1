param([ValidateSet('match','development','curve')][string]$Profile='match')
$ErrorActionPreference='Stop'
. (Join-Path $PSScriptRoot 'slot8_common.ps1')
$root=Assert-Slot8Root
Set-Location -LiteralPath $root
$profileId=if($Profile -eq 'development'){1}else{0}
$preloadVariant=if($Profile -eq 'curve'){1}else{0}
$sourcesBefore=Get-Slot8Sources $root
& (Join-Path $PSScriptRoot 'build_pinnacle.ps1') -Clean -Interface 2 -Calibration 0 -Alliance 1 -TrackingGeometry 1 -PoweredMenu 0 -CompetitionProfile $profileId -PreloadVariant $preloadVariant
if($LASTEXITCODE){throw 'Native Slot8 build failed'}
$sources=Get-Slot8Sources $root
if(($sourcesBefore|ConvertTo-Json -Compress) -cne ($sources|ConvertTo-Json -Compress)){throw 'Build source changed during compilation'}
$folder=Join-Path $root ('work\batch01\artifacts\'+$Profile)
New-Item -ItemType Directory -Path $folder -Force|Out-Null
$binary=@{}
foreach($name in @('hot.package.bin','cold.package.bin')){
    $file=Join-Path $root ('bin\'+$name)
    $binary[$name]=(Get-FileHash -LiteralPath $file).Hash
    Copy-Item -LiteralPath $file -Destination (Join-Path $folder $name) -Force
}
$record=@{profile=$Profile;profile_id=$profileId;preload_variant=$preloadVariant;interface=2;calibration=0;alliance=1;tracking_geometry=1;powered_menu=0;slot=8;
    deadline_ms=$(if($profileId -eq 0){15000}else{60000});cancellation_reserve_ms=350;sources=$sources;binaries=$binary}
$record|ConvertTo-Json -Depth 5|Set-Content -LiteralPath (Join-Path $folder 'build.json') -Encoding utf8
$record|ConvertTo-Json -Depth 5|Set-Content -LiteralPath (Join-Path $root 'work\batch01\current-build.json') -Encoding utf8
Write-Host "SLOT8 BUILD VERIFIED profile=$Profile slot=8; no upload"
