[CmdletBinding()]
param([ValidatePattern('^COM[1-9][0-9]*$')][string]$Port='COM3',[switch]$Deploy,[switch]$UploadOnly)
$ErrorActionPreference='Stop'
$root=(Resolve-Path (Join-Path $PSScriptRoot '..')).Path
if((Split-Path $root -Leaf) -ne '2474V-Skills18-20261212'){throw 'Wrong project folder. No upload.'}
Set-Location -LiteralPath $root
$cfg=Get-Content -Raw (Join-Path $root 'project.pros')|ConvertFrom-Json
if($cfg.'py/state'.upload_options.slot -ne 3){throw 'Project metadata must be Slot 3.'}
if(!(Select-String -LiteralPath (Join-Path $root 'src\competition_autons.cpp') -Pattern 'Profile::skills_neutral' -Quiet)){throw 'Skills route selection not found.'}
$manifest=Join-Path $root 'work\skills18-build.json'
function Get-Inputs {
 $files=@(Get-ChildItem -LiteralPath (Join-Path $root 'src'),(Join-Path $root 'include'),(Join-Path $root 'firmware') -Recurse -File)
 $files+=Get-Item -LiteralPath (Join-Path $root 'Makefile'),(Join-Path $root 'common.mk'),(Join-Path $root 'tools\build_pinnacle.ps1')
 foreach($f in ($files|Sort-Object FullName)) { "$($f.FullName.Substring($root.Length+1))|$((Get-FileHash -LiteralPath $f.FullName).Hash)" }
}
function Assert-Inputs($expected){
 $now=@(Get-Inputs)
 if($now.Count -ne @($expected).Count -or @(Compare-Object -ReferenceObject @($expected) -DifferenceObject $now -CaseSensitive).Count -ne 0){throw 'Build inputs changed. Rebuild required.'}
}
if(!$UploadOnly){
 $before=@(Get-Inputs)
 powershell -NoProfile -ExecutionPolicy Bypass -File (Join-Path $root 'tools\build_pinnacle.ps1') -Clean -Interface 2 -Calibration 0 -Alliance 1 -TrackingGeometry 1 -PoweredMenu 0 -CompetitionProfile 2
 if($LASTEXITCODE -ne 0){throw 'Native Skills build failed.'}
 Assert-Inputs $before
 $b=@{}
 foreach($n in @('hot.package.bin','cold.package.bin')){$b[$n]=(Get-FileHash -LiteralPath (Join-Path $root ('bin\'+$n))).Hash}
 New-Item -ItemType Directory -Path (Split-Path $manifest) -Force|Out-Null
 @{slot=3;profile=2;deadline_ms=60000;reserve_ms=350;inputs=$before;binaries=$b}|ConvertTo-Json -Depth 5|Set-Content -LiteralPath $manifest -Encoding utf8
 Write-Host 'SKILLS18 NATIVE BUILD VERIFIED' -ForegroundColor Green
}
$r=Get-Content -LiteralPath $manifest -Raw|ConvertFrom-Json
if($r.slot -ne 3 -or $r.profile -ne 2 -or $r.deadline_ms -ne 60000){throw 'Unexpected build manifest.'}
Assert-Inputs $r.inputs
foreach($n in @('hot.package.bin','cold.package.bin')){if((Get-FileHash -LiteralPath (Join-Path $root ('bin\'+$n))).Hash -ne $r.binaries.$n){throw "Binary changed: $n"}}
if(!$Deploy){Write-Host 'DRY RUN VERIFIED: Slot 3 only. Use -UploadOnly -Deploy to upload.';return}
$pros=Join-Path $env:USERPROFILE 'AppData\Roaming\Code\User\globalStorage\sigbots.pros\install\pros-cli-windows\pros.exe'
if(!(Test-Path -LiteralPath $pros)){throw 'PROS CLI not found.'}
Get-Process -Name pros,pros-cli -ErrorAction SilentlyContinue|Stop-Process -Force
& $pros upload . $Port --slot 3 --name '2474V SKILLS18' --after none
if($LASTEXITCODE -ne 0){throw 'Upload failed. Retry with -UploadOnly -Deploy; do not reinstall.'}
Write-Host 'SKILLS18 SLOT 3 UPLOADED. SLOTS 1,2,4-8 UNTOUCHED.' -ForegroundColor Green
