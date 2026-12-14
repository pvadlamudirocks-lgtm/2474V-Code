$ErrorActionPreference = 'Stop'
$Root = 'C:\Users\vadla\Downloads\2474V-Slots12-ModeFix-20261212'
$BrainPort = Read-Host 'Direct Brain SYSTEM/programming COM port (not Controller)'
powershell -NoProfile -ExecutionPolicy Bypass -File "$Root\tools\upload_slots12.ps1" -Alliance RED -Slot 1 -Port $BrainPort -Deploy
if ($LASTEXITCODE -ne 0) { throw 'RED upload failed; stop and inspect' }
powershell -NoProfile -ExecutionPolicy Bypass -File "$Root\tools\upload_slots12.ps1" -Alliance BLUE -Slot 2 -Port $BrainPort -Deploy
if ($LASTEXITCODE -ne 0) { throw 'BLUE upload failed; stop and inspect' }
Write-Host 'Only Slots 1/2 targeted. No program automatically started. Disconnect PC for the first Controller Timed Run test.'
