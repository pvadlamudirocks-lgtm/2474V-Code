$ErrorActionPreference='Stop'
$root=(Resolve-Path (Join-Path $PSScriptRoot '..')).Path
$probe=Join-Path $root 'work/autonomous-regression/mode-probe'
Set-Location -LiteralPath $probe
$install=Join-Path $env:USERPROFILE 'AppData/Roaming/Code/User/globalStorage/sigbots.pros/install'
$cli=Join-Path $install 'pros-cli-windows/pros.exe'
$env:PROS_TOOLCHAIN=Join-Path $install 'pros-toolchain-windows/usr'
$env:PATH=(Join-Path $env:PROS_TOOLCHAIN 'bin')+';'+$env:PATH
$state=Join-Path $probe 'work/pros-state';New-Item -ItemType Directory -Force $state|Out-Null
$env:APPDATA=$state;$env:TEMP=$state;$env:TMP=$state;$env:MAKEFLAGS='-j4'
& $cli make clean
if($LASTEXITCODE){throw 'Probe clean failed'}
& $cli make
if($LASTEXITCODE){throw 'Probe build failed'}
