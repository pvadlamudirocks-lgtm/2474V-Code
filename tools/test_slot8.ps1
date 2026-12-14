param([string]$Compiler='C:\Users\vadla\Downloads\2474V-LemLib-2E\work\diagnostics\host-gcc\w64devkit\bin\g++.exe')
$ErrorActionPreference='Stop'
. (Join-Path $PSScriptRoot 'slot8_common.ps1')
$root=Assert-Slot8Root;Set-Location -LiteralPath $root
$cc=(Resolve-Path -LiteralPath $Compiler).Path
$env:PATH=(Split-Path $cc)+';'+$env:PATH
$out=Join-Path $root 'work\batch01';New-Item -ItemType Directory -Path $out -Force|Out-Null
$env:TEMP=$out;$env:TMP=$out
& node tools/prepare_slot8_tests.cjs
if($LASTEXITCODE){throw 'Fixture extraction/preservation regression failed'}
function Run-Test([string]$Name,[string[]]$Sources,[string[]]$Flags=@()){
    $exe=Join-Path $out ($Name+'.exe')
    & $cc -std=c++20 -Wall -Wextra -Werror -Itests/slot8_mocks -Itests -Iinclude -Iwork/batch01/fixtures @Flags @Sources -o $exe
    if($LASTEXITCODE){throw "Compile failed: $Name"}
    & $exe
    if($LASTEXITCODE){throw "Regression failed: $Name"}
}
Run-Test 'session' @('tests/slot8_session_test.cpp','src/competition_session.cpp')
Run-Test 'writers' @('tests/slot8_writer_test.cpp','src/competition_session.cpp')
foreach($profile in @(0,1)){
    $flags=@("-DVALKYRIE_COMPETITION_PROFILE=$profile")
    Run-Test "main-$profile" @('tests/slot8_main_test.cpp','src/competition_session.cpp') $flags
    Run-Test "route-$profile" @('tests/slot8_route_test.cpp') $flags
}
Write-Host 'PASS Slot8 applicable focused regression suites; no hardware I/O'
