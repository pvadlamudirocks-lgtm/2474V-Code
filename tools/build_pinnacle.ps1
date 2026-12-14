param([switch]$Clean,[ValidateRange(0,9)][int]$Interface=2,[ValidateRange(0,16)][int]$Calibration=0,[ValidateRange(0,2)][int]$Alliance=0,[ValidateRange(0,1)][int]$TrackingGeometry=0,[ValidateRange(0,1)][int]$PoweredMenu=0,[string]$ProsExecutable='',[ValidateRange(0,1)][int]$CompetitionProfile=0,[ValidateRange(0,2)][int]$PreloadVariant=0)
$ErrorActionPreference='Stop'
if($PoweredMenu -and ($Interface -ne 2 -or $Calibration -ne 0)){throw 'PoweredMenu requires Interface 2 and Calibration 0'}
$root=(Resolve-Path (Join-Path $PSScriptRoot '..')).Path
Set-Location -LiteralPath $root
$install=Join-Path $env:USERPROFILE 'AppData\Roaming\Code\User\globalStorage\sigbots.pros\install'
$cli=if($ProsExecutable){(Resolve-Path -LiteralPath $ProsExecutable).Path}else{Join-Path $install 'pros-cli-windows\pros.exe'}
$env:PROS_TOOLCHAIN=Join-Path $install 'pros-toolchain-windows\usr'
$env:PATH=(Join-Path $env:PROS_TOOLCHAIN 'bin')+';'+$env:PATH
# Keep CLI settings, temporary files and all build outputs in this project.
$state=Join-Path $root 'work\pinnacle\pros-state'
New-Item -ItemType Directory -Force (Join-Path $state 'PROS') | Out-Null
$old=Join-Path $root 'work\simplification\pros-state\PROS\cli.pros'
$dest=Join-Path $state 'PROS\cli.pros'
if(!(Test-Path $dest) -and (Test-Path $old)){Copy-Item -LiteralPath $old -Destination $dest}
$env:APPDATA=$state;$env:TEMP=$state;$env:TMP=$state
$flags="EXTRA_CXXFLAGS=-DVALKYRIE_AUTON_COMMAND_INTERFACE=$Interface -DVALKYRIE_PINNACLE_CALIBRATION_MODE=$Calibration -DVALKYRIE_ALLIANCE=$Alliance -DVALKYRIE_TRACKING_GEOMETRY=$TrackingGeometry -DVALKYRIE_POWERED_TEST_MENU=$PoweredMenu -DVALKYRIE_COMPETITION_PROFILE=$CompetitionProfile -DVALKYRIE_PRELOAD_VARIANT=$PreloadVariant"
# GNU make does not treat changed command-line macros as object dependencies.
# Never reuse a different selection, an unknown build, or externally replaced binaries.
$selectionPath=Join-Path $root 'work\pinnacle\build-selection.json'
$signature=[ordered]@{version=5;interface=$Interface;calibration=$Calibration;alliance=$Alliance;tracking_geometry=$TrackingGeometry;powered_menu=$PoweredMenu;competition_profile=$CompetitionProfile;preload_variant=$PreloadVariant;cli=$cli;flags=$flags}|ConvertTo-Json -Compress
$selectionKnown=$false
if(Test-Path -LiteralPath $selectionPath){
    try{
        $previous=Get-Content -LiteralPath $selectionPath -Raw|ConvertFrom-Json
        $selectionKnown=$previous.signature -ceq $signature
        foreach($file in @('hot.package.bin','cold.package.bin')){
            $path=Join-Path $root ('bin\'+$file)
            if(!(Test-Path -LiteralPath $path) -or (Get-FileHash -LiteralPath $path).Hash -ne $previous.binaries.$file){$selectionKnown=$false}
        }
    }catch{$selectionKnown=$false}
}
if($Clean -or !$selectionKnown){
    Write-Host "Cleaning for verified build selection: Interface=$Interface Calibration=$Calibration Alliance=$Alliance TrackingGeometry=$TrackingGeometry PoweredMenu=$PoweredMenu"
    & $cli make clean;if($LASTEXITCODE){throw 'pros make clean failed'}
}
& $cli make $flags
if($LASTEXITCODE){throw 'pros make failed'}
$binaries=[ordered]@{}
foreach($file in @('hot.package.bin','cold.package.bin')){
    $path=Join-Path $root ('bin\'+$file)
    if(!(Test-Path -LiteralPath $path)){throw "Build returned without $file"}
    $binaries[$file]=(Get-FileHash -LiteralPath $path).Hash
}
@{signature=$signature;binaries=$binaries}|ConvertTo-Json -Depth 4|Set-Content -LiteralPath $selectionPath
