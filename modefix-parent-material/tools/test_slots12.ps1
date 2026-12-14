$ErrorActionPreference='Stop'
Set-Location -LiteralPath (Join-Path $PSScriptRoot '..')
$cc='C:\Users\vadla\Downloads\2474V-LemLib-2E\work\diagnostics\host-gcc\w64devkit\bin\g++.exe'
$env:PATH=(Split-Path $cc)+';'+$env:PATH;$env:TEMP=(Join-Path (Get-Location) 'evidence');$env:TMP=$env:TEMP
& node tools/prepare_tests.cjs
if($LASTEXITCODE){throw 'Protected source check failed'}
foreach($test in @('slot8_session_test','slot8_writer_test','slot8_main_test')){
 & $cc -std=c++20 -Wall -Wextra -Werror -Itests/slot8_mocks -IRED/include -Ievidence/fixtures ("tests/$test.cpp") RED/src/competition_session.cpp -o ("evidence/$test.exe")
 if($LASTEXITCODE){throw "Compile failed: $test"}
 & (Join-Path (Get-Location) ("evidence/$test.exe"))
 if($LASTEXITCODE){throw "Regression failed: $test"}
}
Write-Host 'PASS Slots1/2 mode/timing targeted regressions; no hardware output'
