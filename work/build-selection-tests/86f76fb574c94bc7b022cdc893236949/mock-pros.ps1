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
