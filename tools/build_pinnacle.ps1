param([switch]$Clean,[ValidateRange(0,9)][int]$Interface=2,[ValidateRange(0,16)][int]$Calibration=0,[ValidateRange(0,2)][int]$Alliance=0)
$ErrorActionPreference='Stop'
$root=(Resolve-Path (Join-Path $PSScriptRoot '..')).Path
Set-Location -LiteralPath $root
$install=Join-Path $env:USERPROFILE 'AppData\Roaming\Code\User\globalStorage\sigbots.pros\install'
$cli=Join-Path $install 'pros-cli-windows\pros.exe'
$env:PROS_TOOLCHAIN=Join-Path $install 'pros-toolchain-windows\usr'
$env:PATH=(Join-Path $env:PROS_TOOLCHAIN 'bin')+';'+$env:PATH
# Keep CLI settings, temporary files and all build outputs in this project.
$state=Join-Path $root 'work\pinnacle\pros-state'
New-Item -ItemType Directory -Force (Join-Path $state 'PROS') | Out-Null
$old=Join-Path $root 'work\simplification\pros-state\PROS\cli.pros'
$dest=Join-Path $state 'PROS\cli.pros'
if(!(Test-Path $dest) -and (Test-Path $old)){Copy-Item -LiteralPath $old -Destination $dest}
$env:APPDATA=$state;$env:TEMP=$state;$env:TMP=$state
if($Clean){& $cli make clean;if($LASTEXITCODE){throw 'pros make clean failed'}}
& $cli make "EXTRA_CXXFLAGS=-DVALKYRIE_AUTON_COMMAND_INTERFACE=$Interface -DVALKYRIE_PINNACLE_CALIBRATION_MODE=$Calibration -DVALKYRIE_ALLIANCE=$Alliance"
if($LASTEXITCODE){throw 'pros make failed'}
