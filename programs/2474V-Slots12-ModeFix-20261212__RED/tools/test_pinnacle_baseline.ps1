$ErrorActionPreference='Stop'
$root=(Resolve-Path (Join-Path $PSScriptRoot '..')).Path
Set-Location $root
$baseline=Join-Path $root 'work\pinnacle\baseline'
if(!(Test-Path (Join-Path $baseline 'src\chassis.cpp'))){
 Add-Type -AssemblyName System.IO.Compression.FileSystem
 [IO.Compression.ZipFile]::ExtractToDirectory((Join-Path $root 'backups\pinnacle-offline-20261201-205407\original-source-config.zip'),$baseline)
}
$cc=Join-Path $root 'work\diagnostics\host-gcc\w64devkit\bin\g++.exe'
$env:PATH=(Split-Path $cc)+';'+$env:PATH;$env:TEMP=$baseline;$env:TMP=$baseline
Set-Location $baseline
$source=[IO.File]::ReadAllText((Join-Path $baseline 'src\autons.cpp'))
$start=$source.IndexOf('void pinnacle_commands() {');$open=$source.IndexOf('{',$start);$depth=1;$end=$open+1
while($depth -gt 0 -and $end -lt $source.Length){if($source[$end] -eq '{'){$depth++};if($source[$end] -eq '}'){$depth--};$end++}
[IO.File]::WriteAllText((Join-Path $baseline 'authored_pinnacle.hpp'),$source.Substring($start,$end-$start))
$results=@()
foreach($name in @('lift','mechanisms','commands','diagnostics')){
 $sources=switch($name){
  'lift' {@('tests/lift_control_test.cpp','src/lift_control.cpp')}
  'mechanisms' {@('tests/mechanisms_test.cpp','src/mechanisms.cpp','src/lift_control.cpp')}
  'commands' {@('tests/auton_commands_test.cpp','src/auton_commands.cpp','src/lift_control.cpp')}
  'diagnostics' {@('tests/drive_diagnostics_test.cpp','src/driver_control.cpp')}
 }
 $exe=Join-Path $baseline ($name+'.exe')
 & $cc -std=c++20 -O0 -g -Iinclude -I. @sources -o $exe
 if($LASTEXITCODE){throw "Baseline compile failed: $name"}
 & $exe
 $results+="$name BASELINE_EXIT=$LASTEXITCODE"
}
Set-Location $root
$results | Set-Content work\pinnacle\baseline-summary.txt
$results
