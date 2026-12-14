$ErrorActionPreference='Stop'
$root=(Resolve-Path (Join-Path $PSScriptRoot '..')).Path
$fixture=Join-Path $root ('work/build-selection-tests/'+[Guid]::NewGuid().ToString('N'))
New-Item -ItemType Directory -Force (Join-Path $fixture 'tools')|Out-Null
Copy-Item (Join-Path $root 'tools/build_pinnacle.ps1') (Join-Path $fixture 'tools/build_pinnacle.ps1')
$mock=Join-Path $fixture 'mock-pros.ps1'
@'
param([Parameter(ValueFromRemainingArguments=$true)][string[]]$Arguments)
Add-Content -LiteralPath $env:VALKYRIE_BUILD_TEST_LOG ($Arguments -join '|')
if($Arguments[0] -ne 'make'){exit 8}
if($Arguments.Count -gt 1 -and $Arguments[1] -eq 'clean'){
 foreach($f in @('bin/hot.package.bin','bin/cold.package.bin')){if(Test-Path -LiteralPath $f){Remove-Item -LiteralPath $f}}
 exit 0
}
if($env:VALKYRIE_BUILD_TEST_FAIL -eq '1'){exit 7}
New-Item -ItemType Directory -Force bin|Out-Null
Set-Content bin/hot.package.bin ($Arguments -join '|')
Set-Content bin/cold.package.bin 'fake-cold'
exit 0
'@|Set-Content -LiteralPath $mock
$oldLog=$env:VALKYRIE_BUILD_TEST_LOG;$oldFail=$env:VALKYRIE_BUILD_TEST_FAIL
$env:VALKYRIE_BUILD_TEST_LOG=Join-Path $fixture 'calls.txt'
$wrapper=Join-Path $fixture 'tools/build_pinnacle.ps1'
function Invoke-Selection([hashtable]$Selection,[int]$ExpectedCalls){
 $before=if(Test-Path $env:VALKYRIE_BUILD_TEST_LOG){@(Get-Content $env:VALKYRIE_BUILD_TEST_LOG).Count}else{0}
 & $wrapper -ProsExecutable $mock @Selection
 $calls=@(Get-Content $env:VALKYRIE_BUILD_TEST_LOG)|Select-Object -Skip $before
 if(@($calls).Count -ne $ExpectedCalls){throw "Expected $ExpectedCalls calls, received $(@($calls).Count)"}
 if($ExpectedCalls -eq 2 -and $calls[0] -ne 'make|clean'){throw 'Configuration change did not clean first'}
}
try{
 Invoke-Selection @{} 2
 Invoke-Selection @{} 1
 Invoke-Selection @{Interface=9} 2
 Invoke-Selection @{Interface=2} 2
 Invoke-Selection @{Calibration=16} 2
 Invoke-Selection @{Calibration=16;Alliance=1} 2
 Invoke-Selection @{Calibration=16;Alliance=1;TrackingGeometry=1} 2
 Invoke-Selection @{Calibration=16;Alliance=1;TrackingGeometry=1} 1
 Invoke-Selection @{Calibration=16;Alliance=1;TrackingGeometry=0} 2
 Invoke-Selection @{PoweredMenu=1} 2
 Invoke-Selection @{PoweredMenu=1} 1
 Invoke-Selection @{PoweredMenu=0} 2
 $invalidMenu=$false
 try{& $wrapper -ProsExecutable $mock -Interface 9 -PoweredMenu 1}catch{$invalidMenu=$true}
 if(!$invalidMenu){throw 'Powered menu allowed incompatible interface'}
 $invalidMenu=$false
 try{& $wrapper -ProsExecutable $mock -Calibration 1 -PoweredMenu 1}catch{$invalidMenu=$true}
 if(!$invalidMenu){throw 'Powered menu allowed active calibration'}
 Set-Content (Join-Path $fixture 'bin/hot.package.bin') 'external replacement'
 Invoke-Selection @{Calibration=16;Alliance=1} 2
 Invoke-Selection @{Calibration=16;Alliance=1;Clean=$true} 2
 $state=Join-Path $fixture 'work/pinnacle/build-selection.json'
 $beforeFailure=Get-Content -LiteralPath $state -Raw
 $env:VALKYRIE_BUILD_TEST_FAIL='1';$failed=$false
 try{Invoke-Selection @{Alliance=2} 2}catch{$failed=$true}
 if(!$failed -or (Get-Content -LiteralPath $state -Raw) -cne $beforeFailure){throw 'Failed build published a valid selection'}
 $env:VALKYRIE_BUILD_TEST_FAIL='0'
 Invoke-Selection @{Alliance=2} 2
 Set-Content -LiteralPath $state 'invalid json'
 Invoke-Selection @{Alliance=2} 2
 Write-Host 'PASS actual build wrapper: unknown/same/changed Interface, Calibration, Alliance; external binary change; forced clean; failed-build state; retry and corrupt state'
}finally{
 $env:VALKYRIE_BUILD_TEST_LOG=$oldLog;$env:VALKYRIE_BUILD_TEST_FAIL=$oldFail
 Set-Location -LiteralPath $root
}
