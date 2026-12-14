param([switch]$UploadOnly,[string]$Port='COM3')
$ErrorActionPreference='Stop'
$red=Join-Path $HOME 'Downloads\2474V-RightPreload-RED-PLUS1-20261212-112224'
$variant='STACK1-NEUTRAL-MATCH15-V2'
$dest=Join-Path $HOME ('Downloads\2474V-RightStackNeutral-Slot7-'+$variant+'-20261212')
$pros=Join-Path $env:USERPROFILE 'AppData\Roaming\Code\User\globalStorage\sigbots.pros\install\pros-cli-windows\pros.exe'
$settings='include\offline_school_settings.hpp';$route='include\t62_school_route.hpp'
$marker='return; // RIGHT PRELOAD AND RETREAT ONLY'
$manifest=Join-Path $dest 'work\right-stack-neutral-slot7.json'
function Hash([string]$p){(Get-FileHash -LiteralPath $p -Algorithm SHA256).Hash}
function WriteText([string]$p,[string]$s){[IO.File]::WriteAllText($p,$s,[Text.UTF8Encoding]::new($false))}
function Inputs {
    $files=@(Get-ChildItem -LiteralPath (Join-Path $dest 'src'),(Join-Path $dest 'include'),(Join-Path $dest 'firmware') -File -Recurse | Sort-Object FullName)
    @($files | ForEach-Object { [pscustomobject]@{path=$_.FullName.Substring($dest.Length+1);sha=(Hash $_.FullName)} })
}
function AssertInputs($expected){
    $now=@(Inputs);$map=@{};foreach($item in $expected){$map[$item.path]=$item.sha}
    if($now.Count -ne $map.Count){throw 'Source file count changed.'}
    foreach($item in $now){if(!$map.ContainsKey($item.path) -or $map[$item.path] -ne $item.sha){throw "Build inputs changed: $($item.path)"}}
}
if(!(Test-Path -LiteralPath $pros -PathType Leaf)){throw 'PROS CLI missing.'}
if(!$UploadOnly){
    $s=Get-Content -LiteralPath (Join-Path $red $settings) -Raw
    $r=Get-Content -LiteralPath (Join-Path $red $route) -Raw
    foreach($a in @('14.747f,15.827f,88.500f','7.671f,15.701f,88.500f','8.249f,15.657f,88.500f','stack1_clearance=288.720','stack1_score=89.120','pickup1_height=0.000')){
        if([regex]::Matches($s,[regex]::Escape($a).Replace(',','\s*,\s*')).Count -ne 1){throw "Base mismatch: $a"}
    }
    if([regex]::Matches($r,[regex]::Escape($marker)).Count -ne 1){throw 'Preload-only marker mismatch.'}
    if(Test-Path -LiteralPath $dest){throw "Project exists: $dest. If already built use -UploadOnly; otherwise rename this folder before retry."}
    $baseSettings=Hash (Join-Path $red $settings);$baseRoute=Hash (Join-Path $red $route)
    Copy-Item -LiteralPath $red -Destination $dest -Recurse
    $new=@'
// RIGHT STACK1 + NEUTRAL V2 - preserve the entire RED PLUS1 preload.
    {
        const Pose right_pickup{19.981f,31.805f,32.670f};
        const Pose right_score{19.783f,22.385f,162.960f};
        const Pose neutral_recorded{2.953f,47.459f,356.290f};
        const Pose pickup_stage=behind(right_pickup,6.f);
        const Pose goal_stage=behind(right_score,6.f);
        telemetry::printf("RIGHT STACK NEUTRAL BEGIN\n");
        // Lower during the first turn; no approach to the stack until home is verified.
        if(!r.liftTo(pickup1_height,4000))return;
        if(!r.turnToHeading(headingTo(retreatPreload,pickup_stage),1800,{.maxSpeed=65}))return;
        if(!r.waitForLift())return;
        if(!r.moveToPoint(pickup_stage.x,pickup_stage.y,1800,{.forwards=true,.maxSpeed=55.f}))return;
        if(!r.prepareStackPickup(pickup_stage,right_pickup))return;
        if(!r.waitForLift()||!r.verifyPose(right_pickup))return;
        if(!r.closeClaw()||!r.delay(120))return;
        telemetry::printf("RIGHT STACK1 CLAMPED\n");
        if(!r.liftTo(stack1_clearance,3500)||!r.waitForLift())return;
        telemetry::printf("RIGHT STACK1 CLEARANCE READY\n");
        if(!r.turnToHeading(headingTo(right_pickup,goal_stage),1800,{.maxSpeed=65}))return;
        if(!r.moveToPoint(goal_stage.x,goal_stage.y,1800,{.forwards=true,.maxSpeed=45.f}))return;
        if(!r.turnToHeading(right_score.heading,1500,{.maxSpeed=55}))return;
        if(!r.verifyPose(goal_stage)||!r.waitForLift())return;
        if(!r.moveToPoint(right_score.x,right_score.y,1800,{.forwards=true,.maxSpeed=25.f}))return;
        if(!r.verifyPose(right_score)||!r.waitForLift())return;
        if(!r.liftTo(stack1_score,2500)||!r.waitForLift()||!r.verifyPose(right_score))return;
        if(!r.openClaw(right_score,stack1_score)||!r.delay(120))return;
        telemetry::printf("RIGHT STACK1 RELEASE COMPLETE\n");
        // Back out before turning; lower to the recorded neutral travel height range.
        if(!retreat(r,goal_stage,1800,45.f))return;
        if(!r.liftTo(preload_score,2500))return;
        const float travel=headingTo(goal_stage,neutral_recorded);
        if(!r.turnToHeading(travel,1800,{.maxSpeed=65}))return;
        if(!r.waitForLift())return;
        telemetry::printf("RIGHT STACK NEUTRAL DRIVE %.3f,%.3f\n",neutral_recorded.x,neutral_recorded.y);
        if(!r.moveToPoint(neutral_recorded.x,neutral_recorded.y,2500,{.forwards=true,.maxSpeed=65.f}))return;
        if(!r.verifyPose(Pose{neutral_recorded.x,neutral_recorded.y,travel}))return;
        telemetry::printf("RIGHT STACK NEUTRAL ENDPOINT VERIFIED\n");
        return;
    }
'@
    WriteText (Join-Path $dest $route) ($r.Replace($marker,$new))
    foreach($f in @('include\competition_session.hpp','src\competition_session.cpp','src\main.cpp','src\competition_autons.cpp')){
        if((Hash (Join-Path $red $f)) -ne (Hash (Join-Path $dest $f))){throw "Mode source changed: $f"}
    }
    $before=@(Inputs)
    Push-Location -LiteralPath $dest
    try{
        & powershell.exe -NoProfile -ExecutionPolicy Bypass -File '.\tools\build_pinnacle.ps1' -Clean -Interface 2 -Calibration 0 -Alliance 1 -TrackingGeometry 1 -PoweredMenu 0
        if($LASTEXITCODE -ne 0){throw 'Native build failed. No upload.'}
    }finally{Pop-Location}
    AssertInputs $before
    if((Hash (Join-Path $red $settings)) -ne $baseSettings -or (Hash (Join-Path $red $route)) -ne $baseRoute -or (Hash (Join-Path $dest $settings)) -ne $baseSettings){throw 'Base source changed.'}
    $b=@{};foreach($f in @('hot.package.bin','cold.package.bin')){$b[$f]=Hash (Join-Path $dest ('bin\'+$f))}
    New-Item -ItemType Directory -Path (Split-Path $manifest) -Force | Out-Null
    @{slot=7;variant=$variant;inputs=$before;binaries=$b}|ConvertTo-Json -Depth 6|Set-Content -LiteralPath $manifest -Encoding UTF8
    Write-Host 'SLOT 7 STACK NEUTRAL NATIVE BUILD VERIFIED' -ForegroundColor Green
}
$m=Get-Content -LiteralPath $manifest -Raw|ConvertFrom-Json
if($m.slot -ne 7 -or $m.variant -ne $variant){throw 'Build manifest mismatch.'}
AssertInputs $m.inputs
foreach($f in @('hot.package.bin','cold.package.bin')){if((Hash (Join-Path $dest ('bin\'+$f))) -ne $m.binaries.$f){throw "Binary changed: $f"}}
Get-Process -Name pros,pros-cli -ErrorAction SilentlyContinue|Stop-Process -Force
$name='2474V R STACK N'
Push-Location -LiteralPath $dest
try{
    & $pros upload . $Port --slot 7 --name $name --after none
    if($LASTEXITCODE -ne 0){throw 'Upload failed. Reconnect USB; use -UploadOnly .'}
}finally{Pop-Location}
Write-Host "SLOT 7 STACK NEUTRAL UPLOADED: $name" -ForegroundColor Green
Write-Host 'Slots 1-6 and 8 untouched.'
