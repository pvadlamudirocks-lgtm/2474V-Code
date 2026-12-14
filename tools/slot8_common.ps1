$ErrorActionPreference='Stop'
function Assert-Slot8Root {
    $expected='C:\Users\vadla\Downloads\2474V-Competition-EXP-SLOT8'
    $root=(Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '..')).Path
    if($root.TrimEnd('\') -ine $expected){throw 'Slot8 helper must run from the exact EXP-SLOT8 project'}
    if((Get-Item -LiteralPath $root).Attributes -band [IO.FileAttributes]::ReparsePoint){throw 'Reparse-point project roots are forbidden'}
    $cfg=Get-Content -LiteralPath (Join-Path $root 'project.pros') -Raw|ConvertFrom-Json
    if($cfg.'py/state'.upload_options.slot -ne 8){throw 'Experimental metadata must specify slot8'}
    if((Get-FileHash -LiteralPath (Join-Path $root 'firmware\LemLib.a')).Hash -ne '02B95C0657A22A699E776817674ED9BB8F90728D4E4EF91115BE893AC7C72043'){throw 'Preserved modified LemLib archive changed'}
    return $root
}
function Get-Slot8Sources([string]$Root) {
    $paths=@(foreach($dir in @('src','include','firmware')){
        Get-ChildItem -LiteralPath (Join-Path $Root $dir) -Recurse -File|
            Where-Object Extension -in '.cpp','.c','.cc','.h','.hpp','.a','.ld','.mk'
    })
    foreach($name in @('Makefile','common.mk','project.pros','tools\build_pinnacle.ps1','tools\build_slot8.ps1','tools\upload_slot8.ps1','tools\slot8_common.ps1')){
        $paths+=Get-Item -LiteralPath (Join-Path $Root $name)
    }
    # Compatible with Windows PowerShell5.1: avoid newer Path.GetRelativePath.
    return @($paths|Sort-Object FullName -Unique|ForEach-Object {
        [pscustomobject]@{path=$_.FullName.Substring($Root.Length+1);sha256=(Get-FileHash -LiteralPath $_.FullName).Hash}
    })
}
