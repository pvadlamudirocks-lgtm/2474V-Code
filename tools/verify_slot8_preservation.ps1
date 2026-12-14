$ErrorActionPreference='Stop'
. (Join-Path $PSScriptRoot 'slot8_common.ps1')
$root=Assert-Slot8Root
$freeze='C:\Users\vadla\Downloads\2474V_COMPETITION_FREEZE_20261212-013813'
$manifest=@(Import-Csv -LiteralPath (Join-Path $root 'checkpoints\baseline\frozen-manifest.csv'))
if($manifest.Count -ne 791){throw 'Incomplete baseline manifest'}
$allowed=@('src\main.cpp','src\robot_runtime.cpp','src\telemetry_queue.cpp','include\simple_auton.hpp','include\t62_school_route.hpp','project.pros','tools\build_pinnacle.ps1','src\chassis.cpp','include\chassis.hpp','src\lift_control.cpp','include\lift_control.hpp','include\v8_lift_service.hpp','tools\prepare_slot8_tests.cjs','tools\verify_slot8_preservation.ps1')
$protected=0
foreach($entry in $manifest){
    foreach($base in @((Join-Path $freeze 'Competition-Final'),'C:\Users\vadla\Downloads\2474V-Competition-Final')){
        if((Get-FileHash -LiteralPath (Join-Path $base $entry.path)).Hash -ne $entry.sha256){throw "Preserved competition file changed: $base\$($entry.path)"}
    }
    if($entry.path -match '^(src|include|firmware|tools)\\' -and $entry.path -notin $allowed){
        if((Get-FileHash -LiteralPath (Join-Path $root $entry.path)).Hash -ne $entry.sha256){throw "Protected EXP behavior/dependency changed: $($entry.path)"}
        $protected++
    }
}
$driverBase=Join-Path $freeze 'Driver-Skills';$driver='C:\Users\vadla\Downloads\2474V-Driver-Skills';$driverCount=0
foreach($p in Get-ChildItem -LiteralPath $driverBase -File -Recurse -Force){
    $rel=$p.FullName.Substring($driverBase.Length+1)
    if((Get-FileHash -LiteralPath $p.FullName).Hash -ne (Get-FileHash -LiteralPath (Join-Path $driver $rel)).Hash){throw "Driver Skills changed: $rel"}
    $driverCount++
}
Add-Type -AssemblyName System.IO.Compression.FileSystem
$zip=[IO.Compression.ZipFile]::OpenRead((Join-Path $root 'checkpoints\baseline\original-791-files.zip'))
try{
    if($zip.Entries.Count -ne 791){throw 'Incomplete baseline archive'}
    foreach($entry in $manifest){
        $z=$zip.GetEntry($entry.path);if(!$z){throw "Baseline ZIP entry missing: $($entry.path)"}
        $stream=$z.Open();$hash=[Security.Cryptography.SHA256]::Create()
        try{$actual=([BitConverter]::ToString($hash.ComputeHash($stream))).Replace('-','')}finally{$stream.Dispose();$hash.Dispose()}
        if($actual -ne $entry.sha256){throw "Baseline archive mismatch: $($entry.path)"}
    }
}finally{$zip.Dispose()}
$records=@()
foreach($profile in @('curve','development','match')){
    $dir=Join-Path $root ('work\batch01\artifacts\'+$profile)
    $r=Get-Content -LiteralPath (Join-Path $dir 'build.json') -Raw|ConvertFrom-Json
    $now=Get-Slot8Sources $root
    if($now.Count -ne $r.sources.Count){throw 'Artifact source count mismatch'}
    for($i=0;$i -lt $now.Count;$i++){if($now[$i].path -cne $r.sources[$i].path -or $now[$i].sha256 -ne $r.sources[$i].sha256){throw "Outdated $profile build: $($now[$i].path)"}}
    foreach($name in @('hot.package.bin','cold.package.bin')){if((Get-FileHash -LiteralPath (Join-Path $dir $name)).Hash -ne $r.binaries.$name){throw "Artifact mismatch $profile/$name"}}
    $records+=[pscustomobject]@{profile=$profile;hot_sha256=$r.binaries.'hot.package.bin';cold_sha256=$r.binaries.'cold.package.bin'}
}
$result=[ordered]@{frozen_competition_files_verified=791;original_competition_files_verified=791;driver_skills_files_verified=$driverCount;
    baseline_zip_files_verified=791;protected_experimental_files_unchanged=$protected;modified_original_files=$allowed;builds=$records;upload_performed=$false}
$result|ConvertTo-Json -Depth 5|Set-Content -LiteralPath (Join-Path $root 'work\batch01\preservation.json') -Encoding utf8
$result|ConvertTo-Json -Depth 5
