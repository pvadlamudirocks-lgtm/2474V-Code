param(
    [Parameter(Mandatory=$true)][ValidateSet('RED','BLUE')][string]$Alliance,
    [switch]$UploadOnly,
    [string]$Port='COM3'
)
$ErrorActionPreference='Stop'
$Alliance=$Alliance.ToUpperInvariant()
$slot=if($Alliance -eq 'RED'){1}else{2}
$base=Join-Path $HOME ('Downloads\2474V-Slots12-ModeFix-20261212\'+$Alliance)
$dest=Join-Path $HOME ('Downloads\2474V-LeftPreload-Final-20261212\'+$Alliance)
$pros=Join-Path $env:USERPROFILE 'AppData\Roaming\Code\User\globalStorage\sigbots.pros\install\pros-cli-windows\pros.exe'
$route='include\t62_school_route.hpp'
$settings='include\offline_school_settings.hpp'
$manifest=Join-Path $dest 'work\left-preload-build.json'
function Hash([string]$p){(Get-FileHash -LiteralPath $p -Algorithm SHA256).Hash}
function Inputs {
    $roots=@('src','include','firmware','tools') | ForEach-Object {Join-Path $dest $_}
    $files=@(Get-ChildItem -LiteralPath $roots -File -Recurse)
    $files+=@(Get-ChildItem -LiteralPath $dest -File | Where-Object {$_.Name -in @('Makefile','common.mk','project.pros')})
    @($files | ForEach-Object {[pscustomobject]@{path=$_.FullName.Substring($dest.Length+1);sha=(Hash $_.FullName)}})
}
function AssertInputs($expected){
    $now=@(Inputs);$map=@{};foreach($item in $expected){$map[$item.path]=$item.sha}
    if($now.Count -ne $map.Count){throw 'Build input count changed.'}
    foreach($item in $now){if(!$map.ContainsKey($item.path) -or $map[$item.path] -ne $item.sha){throw "Build input changed: $($item.path)"}}
}
if(!(Test-Path -LiteralPath $pros -PathType Leaf)){throw 'PROS CLI not found.'}
if(!$UploadOnly){
    $s=Get-Content -LiteralPath (Join-Path $base $settings) -Raw
    $r=Get-Content -LiteralPath (Join-Path $base $route) -Raw
    foreach($anchor in @('-13.747f,15.801f,271.500f','-7.671f,15.701f,271.500f','-8.249f,15.657f,271.500f')){
        if([regex]::Matches($s,[regex]::Escape($anchor).Replace(',','\s*,\s*')).Count -ne 1){throw "Unexpected left-side anchor: $anchor. No upload."}
    }
    $marker='if(stage==7)return;'
    $pattern='telemetry::printf\("T75 PRELOAD COMPLETE\\n"\);\s*if\(stage==7\)return;'
    if([regex]::Matches($r,$pattern).Count -ne 1 -or [regex]::Matches($r,[regex]::Escape($marker)).Count -ne 1){throw 'Expected post-retreat cutoff missing. No upload.'}
    if(Test-Path -LiteralPath $dest){throw "Destination already exists: $dest. Use -UploadOnly if built; otherwise rename the destination and rerun."}
    New-Item -ItemType Directory -Path (Split-Path $dest) -Force | Out-Null
    Copy-Item -LiteralPath $base -Destination $dest -Recurse
    $patched=$r.Replace($marker,'return; // LEFT PRELOAD AND RETREAT ONLY')
    [IO.File]::WriteAllText((Join-Path $dest $route),$patched,[Text.UTF8Encoding]::new($false))
    if((Hash (Join-Path $dest $settings)) -ne (Hash (Join-Path $base $settings))){throw 'Settings changed.'}
    foreach($f in @('include\competition_session.hpp','src\competition_session.cpp','src\main.cpp','src\competition_autons.cpp')){
        if((Hash (Join-Path $dest $f)) -ne (Hash (Join-Path $base $f))){throw "Competition mode source changed: $f"}
    }
    $before=@(Inputs)
    Push-Location -LiteralPath $dest
    try{
        & powershell.exe -NoProfile -ExecutionPolicy Bypass -File '.\tools\build_pinnacle.ps1' -Clean -Interface 2 -Calibration 0 -Alliance $slot -TrackingGeometry 1 -PoweredMenu 0
        if($LASTEXITCODE -ne 0){throw 'Native build failed. No upload.'}
    }finally{Pop-Location}
    AssertInputs $before
    $bins=@{}
    foreach($f in @('hot.package.bin','cold.package.bin')){$bins[$f]=Hash (Join-Path $dest ('bin\'+$f))}
    New-Item -ItemType Directory -Path (Split-Path $manifest) -Force | Out-Null
    @{slot=$slot;alliance=$Alliance;inputs=$before;binaries=$bins;variant='LEFT-PRELOAD-ONLY-V1'}|ConvertTo-Json -Depth 6|Set-Content -LiteralPath $manifest -Encoding UTF8
    Write-Host "SLOT $slot $Alliance LEFT PRELOAD BUILD VERIFIED" -ForegroundColor Green
}
$m=Get-Content -LiteralPath $manifest -Raw | ConvertFrom-Json
if($m.slot -ne $slot -or $m.alliance -ne $Alliance -or $m.variant -ne 'LEFT-PRELOAD-ONLY-V1'){throw 'Unexpected build manifest.'}
AssertInputs $m.inputs
foreach($f in @('hot.package.bin','cold.package.bin')){if((Hash (Join-Path $dest ('bin\'+$f))) -ne $m.binaries.$f){throw "Binary changed: $f"}}
Get-Process -Name pros,pros-cli -ErrorAction SilentlyContinue | Stop-Process -Force
Push-Location -LiteralPath $dest
try{
    & $pros upload . $Port --slot $slot --name "2474V $Alliance LEFT" --after none
    if($LASTEXITCODE -ne 0){throw "Slot $slot upload failed. Reconnect USB and rerun with -Alliance $Alliance -UploadOnly."}
}finally{Pop-Location}
Write-Host "SLOT $slot $Alliance LEFT PRELOAD UPLOADED" -ForegroundColor Green
Write-Host 'All other slots unchanged. Original source project preserved.'
