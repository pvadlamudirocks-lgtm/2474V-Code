param([string]$Compiler='C:\Users\vadla\Downloads\2474V-LemLib-2E\work\diagnostics\host-gcc\w64devkit\bin\g++.exe')
$ErrorActionPreference='Stop'
. (Join-Path $PSScriptRoot 'slot8_common.ps1')
$root=Assert-Slot8Root;Set-Location -LiteralPath $root
$out=Join-Path $root 'work\batch2a'
$env:TEMP=$out;$env:TMP=$out;$env:PATH=(Split-Path $Compiler)+';'+$env:PATH
& node tools/prepare_batch2a_tests.cjs
if($LASTEXITCODE){throw 'Batch2A protected source/fixture failure'}
foreach($name in @('slot8_batch2a_test','slot8_batch2a_sensors_test')){
 $sources=@("tests/$name.cpp")
 if($name -eq 'slot8_batch2a_test'){$sources+='src/lift_control.cpp'}
 & $Compiler -std=c++20 -Wall -Wextra -Werror -Wno-misleading-indentation -Iinclude -Iwork/batch2a/fixtures @sources -o (Join-Path $out ($name+'.exe'))
 if($LASTEXITCODE){throw "Host compile failed: $name"}
 & (Join-Path $out ($name+'.exe'))
 if($LASTEXITCODE){throw "Test failed: $name"}
}
Write-Host 'PASS focused Batch2A regressions; no hardware I/O'
