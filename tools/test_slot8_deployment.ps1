$ErrorActionPreference='Stop'
. (Join-Path $PSScriptRoot 'slot8_common.ps1')
$root=Assert-Slot8Root
$helper=Join-Path $PSScriptRoot 'upload_slot8.ps1'
foreach($slot in @(0,1,2,3,4,5,6,7,9)){
    $rejected=$false
    try{& $helper -Slot $slot -Port COM99}catch{$rejected=$true}
    if(!$rejected){throw "Unsafe slot accepted: $slot"}
}
$dry=(& $helper -Slot 8 -Port COM99 *>&1|Out-String)
if($dry -notmatch 'DRY RUN: pros upload . COM99 --slot 8' -or $dry -notmatch '--after none'){throw 'Missing explicit guarded dry run'}
$wrong=Join-Path $root 'work\batch01\helper-wrong-root\tools'
New-Item -ItemType Directory -Path $wrong -Force|Out-Null
Copy-Item -LiteralPath $helper -Destination (Join-Path $wrong 'upload_slot8.ps1') -Force
Copy-Item -LiteralPath (Join-Path $PSScriptRoot 'slot8_common.ps1') -Destination (Join-Path $wrong 'slot8_common.ps1') -Force
$rejected=$false
try{& (Join-Path $wrong 'upload_slot8.ps1') -Port COM99}catch{$rejected=$true}
if(!$rejected){throw 'Wrong-root helper accepted'}
$recordPath=Join-Path $root 'work\batch01\current-build.json'
$original=[IO.File]::ReadAllBytes($recordPath)
try{
    foreach($kind in @('binary','source')){
        $record=[Text.Encoding]::UTF8.GetString($original)|ConvertFrom-Json
        if($kind -eq 'binary'){$record.binaries.'hot.package.bin'='INVALID'}else{$record.sources[0].sha256='INVALID'}
        $record|ConvertTo-Json -Depth 5|Set-Content -LiteralPath $recordPath -Encoding utf8
        $rejected=$false
        try{& $helper -Port COM99}catch{$rejected=$true}
        if(!$rejected){throw "Stale $kind evidence accepted"}
    }
}finally{[IO.File]::WriteAllBytes($recordPath,$original)}
Write-Host 'PASS deployment guard: slots0-7/9 rejected, slot8 dry-run only, wrong root/stale source/stale binary rejected; no serial call'
