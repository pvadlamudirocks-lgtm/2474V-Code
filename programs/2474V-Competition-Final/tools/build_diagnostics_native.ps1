param([ValidateSet(0,1)][int]$HeadingHold=1,[ValidateSet(0,1)][int]$Powered6E1=0)
$ErrorActionPreference='Stop'
$root=(Resolve-Path (Join-Path $PSScriptRoot '..')).Path
if((Get-Location).Path -ine $root){throw 'Run from the LemLib-2E project root'}
$toolBin=Join-Path $env:APPDATA 'Code\User\globalStorage\sigbots.pros\install\pros-toolchain-windows\usr\bin'
$out=Join-Path $root "work\phase6e1\build-powered$Powered6E1-hh$HeadingHold"
New-Item -ItemType Directory -Path $out -Force | Out-Null
$env:TMP=Join-Path $root 'work\diagnostics\tmp';$env:TEMP=$env:TMP
New-Item -ItemType Directory -Path $env:TMP -Force | Out-Null
function Run([string]$exe,[string[]]$argv){& (Join-Path $toolBin $exe) @argv;if($LASTEXITCODE -ne 0){throw "$exe failed ($LASTEXITCODE)"}}
$machine=@('-mcpu=cortex-a9','-mfpu=neon-fp16','-mfloat-abi=hard','-Os','-g','-mthumb')
$gcc=@('-ffunction-sections','-fdata-sections','-funwind-tables','-Wno-psabi')
$compile=$machine+$gcc+@('-D_POSIX_THREADS','-D_UNIX98_THREAD_MUTEX_ATTRIBUTES','-D_POSIX_TIMERS','-D_POSIX_MONOTONIC_CLOCK','-D_PROS_INCLUDE_LIBLVGL_LLEMU_H','-D_PROS_INCLUDE_LIBLVGL_LLEMU_HPP','-Iinclude',"-DVALKYRIE_HEADING_HOLD=$HeadingHold","-DVALKYRIE_6E1_POWERED=$Powered6E1",'-Wall','-Wextra','-Wformat=2')
$objects=@()
foreach($file in Get-ChildItem src -Recurse -File | Where-Object Extension -eq '.cpp'){
    $object=Join-Path $out ($file.BaseName+'.o');Run 'arm-none-eabi-g++.exe' ($compile+@('-std=gnu++23','-c',$file.FullName,'-o',$object));$objects+=$object;Write-Output "Compiled $($file.Name)"
}
foreach($file in Get-ChildItem static -File){$object=Join-Path $out ($file.Name+'.asset.o');Run 'arm-none-eabi-objcopy.exe' @('-I','binary','-O','elf32-littlearm','-B','arm',('static/'+$file.Name),$object);$objects+=$object}
$timestamp=Join-Path $out 'timestamp.c'
'const int _PROS_COMPILE_TIMESTAMP_INT = 0; char const * const _PROS_COMPILE_TIMESTAMP = __DATE__ " " __TIME__; char const * const _PROS_COMPILE_DIRECTORY = "direct audited build";' | Set-Content $timestamp
$timestampObject=Join-Path $out 'timestamp.o'
Run 'arm-none-eabi-gcc.exe' ($compile+@('-std=gnu2x','-c',$timestamp,'-o',$timestampObject))
$libs=@(Get-ChildItem firmware -Filter '*.a' | ForEach-Object {'firmware/'+$_.Name})
$coldLibs=@($libs | Where-Object {$_ -notmatch '/lib[cm]\.a$'})
$link=$machine+$gcc+@('-nostdlib')
$common=@('-Wl,--gc-sections,--start-group')+$libs+@('-lgcc','-lstdc++','-Wl,--end-group,-Tfirmware/v5-common.ld,--no-warn-rwx-segments,--sort-section=alignment,--sort-common')
$cold=Join-Path $out 'cold.package.elf'
Run 'arm-none-eabi-g++.exe' ($link+@('-Wl,--gc-keep-exported,--whole-archive')+$coldLibs+@('-lstdc++','-Wl,--no-whole-archive,-Tfirmware/v5.ld')+$common+@('-o',$cold))
Run 'arm-none-eabi-objcopy.exe' (@('--strip-symbol=install_hot_table','--strip-symbol=__libc_init_array','--strip-symbol=_PROS_COMPILE_DIRECTORY','--strip-symbol=_PROS_COMPILE_TIMESTAMP','--strip-symbol=_PROS_COMPILE_TIMESTAMP_INT',$cold,$cold))
$hot=Join-Path $out 'hot.package.elf'
$exports=@('tick','submit','worker','lift','start_worker','construct') | ForEach-Object {'-Wl,--undefined=valkyrie_native_review_'+$_}
Run 'arm-none-eabi-g++.exe' ($link+@('-nostartfiles',('-Wl,-R,'+$cold))+$objects+@($timestampObject)+$libs+@('-Wl,-Tfirmware/v5-hot.ld')+$common+$exports+@('-o',$hot))
Run 'arm-none-eabi-objcopy.exe' @($cold,'-O','binary','-R','.hot_init',(Join-Path $out 'cold.package.bin'))
Run 'arm-none-eabi-objcopy.exe' @($hot,'-O','binary',(Join-Path $out 'hot.package.bin'))
Run 'arm-none-eabi-size.exe' @($cold,$hot)
Write-Output "PASS: fresh compile/link and V5 binaries, heading hold=$HeadingHold powered6e1=$Powered6E1, output=$out; no upload"
