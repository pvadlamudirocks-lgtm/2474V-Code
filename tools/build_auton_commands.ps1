param([ValidateSet(0,1)][int]$Commands=0)
# Direct use of the installed PROS ARM tools when sandboxed MSYS make cannot run.
# This is compile/link verification only; never uploads and never changes firmware.
$ErrorActionPreference='Stop'
$root=(Resolve-Path (Join-Path $PSScriptRoot '..')).Path
if((Get-Location).Path -ine $root){throw 'Run from project root'}
$bin=Join-Path $env:APPDATA 'Code\User\globalStorage\sigbots.pros\install\pros-toolchain-windows\usr\bin'
$out=Join-Path $root "work\auton-command-interface\build-$Commands"
New-Item -ItemType Directory -Force -Path $out | Out-Null
$env:TEMP=$out;$env:TMP=$out
function Run([string]$name,[string[]]$argv){& (Join-Path $bin $name) @argv;if($LASTEXITCODE){throw "$name failed ($LASTEXITCODE)"}}
$machine=@('-mcpu=cortex-a9','-mfpu=neon-fp16','-mfloat-abi=hard','-Os','-g','-mthumb')
$flags=@('-ffunction-sections','-fdata-sections','-funwind-tables','-Wno-psabi')
$compile=$machine+$flags+@('-D_POSIX_THREADS','-D_UNIX98_THREAD_MUTEX_ATTRIBUTES','-D_POSIX_TIMERS','-D_POSIX_MONOTONIC_CLOCK','-D_PROS_INCLUDE_LIBLVGL_LLEMU_H','-D_PROS_INCLUDE_LIBLVGL_LLEMU_HPP','-Iinclude',"-DVALKYRIE_AUTON_COMMAND_INTERFACE=$Commands",'-Wall','-Wextra','-Wformat=2')
$objects=@()
foreach($file in Get-ChildItem src -Recurse -File -Filter '*.cpp'){
    $object=Join-Path $out ($file.BaseName+'.o')
    Run 'arm-none-eabi-g++.exe' ($compile+@('-std=gnu++23','-c',$file.FullName,'-o',$object))
    $objects+=$object;Write-Output "Compiled $($file.Name)"
}
foreach($file in Get-ChildItem static -File){
    $object=Join-Path $out ($file.Name+'.asset.o')
    Run 'arm-none-eabi-objcopy.exe' @('-I','binary','-O','elf32-littlearm','-B','arm',('static/'+$file.Name),$object)
    $objects+=$object
}
$timestamp=Join-Path $out 'timestamp.c'
'const int _PROS_COMPILE_TIMESTAMP_INT=0; char const * const _PROS_COMPILE_TIMESTAMP=__DATE__ " " __TIME__; char const * const _PROS_COMPILE_DIRECTORY="command interface verification";' | Set-Content $timestamp
$stamp=Join-Path $out 'timestamp.o'
Run 'arm-none-eabi-gcc.exe' ($compile+@('-std=gnu2x','-c',$timestamp,'-o',$stamp))
$libs=@(Get-ChildItem firmware -Filter '*.a' | ForEach-Object {'firmware/'+$_.Name})
$coldLibs=@($libs | Where-Object {$_ -notmatch '/lib[cm]\.a$'})
$link=$machine+$flags+@('-nostdlib')
$common=@('-Wl,--gc-sections,--start-group')+$libs+@('-lgcc','-lstdc++','-Wl,--end-group,-Tfirmware/v5-common.ld,--no-warn-rwx-segments,--sort-section=alignment,--sort-common')
$cold=Join-Path $out 'cold.package.elf';$hot=Join-Path $out 'hot.package.elf'
Run 'arm-none-eabi-g++.exe' ($link+@('-Wl,--gc-keep-exported,--whole-archive')+$coldLibs+@('-lstdc++','-Wl,--no-whole-archive,-Tfirmware/v5.ld')+$common+@('-o',$cold))
Run 'arm-none-eabi-objcopy.exe' @('--strip-symbol=install_hot_table','--strip-symbol=__libc_init_array','--strip-symbol=_PROS_COMPILE_DIRECTORY','--strip-symbol=_PROS_COMPILE_TIMESTAMP','--strip-symbol=_PROS_COMPILE_TIMESTAMP_INT',$cold,$cold)
Run 'arm-none-eabi-g++.exe' ($link+@('-nostartfiles',('-Wl,-R,'+$cold))+$objects+@($stamp)+$libs+@('-Wl,-Tfirmware/v5-hot.ld')+$common+@('-o',$hot))
Run 'arm-none-eabi-objcopy.exe' @($cold,'-O','binary','-R','.hot_init',(Join-Path $out 'cold.package.bin'))
Run 'arm-none-eabi-objcopy.exe' @($hot,'-O','binary',(Join-Path $out 'hot.package.bin'))
Run 'arm-none-eabi-size.exe' @($cold,$hot)
Write-Output "PASS installed PROS ARM compile/link, V5 binaries, Commands=$Commands; no upload"
