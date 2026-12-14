param([string]$Compiler='C:\Users\vadla\Downloads\2474V-LemLib-2E\work\diagnostics\host-gcc\w64devkit\bin\g++.exe')
$ErrorActionPreference='Stop'
. (Join-Path $PSScriptRoot 'slot8_common.ps1')
$root=Assert-Slot8Root;Set-Location -LiteralPath $root
$out=Join-Path $root 'work\batch2b';$env:TEMP=$out;$env:TMP=$out;$env:PATH=(Split-Path $Compiler)+';'+$env:PATH
& node tools/prepare_slot8_batch2b.cjs
if($LASTEXITCODE){throw 'Protected source/fixtures failed'}
& $Compiler -std=c++20 -Wall -Wextra -Werror -Wno-misleading-indentation -Iinclude -Iwork/batch2b/fixtures tests/slot8_batch2b_test.cpp -o work/batch2b/fast-test.exe
if($LASTEXITCODE){throw 'Fast test compile failed'}
& .\work\batch2b\fast-test.exe
if($LASTEXITCODE){throw 'Fast regression failed'}

& node tools/prepare_slot8_tests.cjs
if($LASTEXITCODE){throw 'Fallback source regression failed'}
& $Compiler -std=c++20 -Wall -Wextra -Werror -DVALKYRIE_PRELOAD_VARIANT=1 -Itests -Iinclude -Iwork/batch01/fixtures tests/slot8_fast_route_test.cpp -o work/batch2b/fast-route-test.exe
if($LASTEXITCODE){throw 'Candidate route compile failed'}
& .\work\batch2b\fast-route-test.exe
if($LASTEXITCODE){throw 'Candidate route regression failed'}
