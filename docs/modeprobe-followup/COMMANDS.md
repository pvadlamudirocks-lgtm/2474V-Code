# Fast operator procedure and exact commands

No commands here have been executed against a robot. First run the existing slot3 no-output probe with PC USB removed from the controller and Brain. Follow REPORT.md steps1-3. Record the controller countdown and Brain A-callback count; no upload or source edit is needed to do that.

## Direct-Brain logging of the existing probe

Connect USB data cable PC -> BRAIN only. No PC -> controller USB. Close all other terminals/monitors. The COM number may change; do not assume COM3 is the direct Brain port.

```powershell
Set-Location 'C:\Users\vadla\Downloads\2474V-LemLib-2E'
$pros = Join-Path $env:USERPROFILE 'AppData\Roaming\Code\User\globalStorage\sigbots.pros\install\pros-cli-windows\pros.exe'
$env:APPDATA = Join-Path (Get-Location) 'work\modeprobe-followup\pros-state'
New-Item -ItemType Directory -Force $env:APPDATA | Out-Null
& $pros lsusb
$log = Join-Path $env:USERPROFILE ('Downloads\ModeProbe-DirectBrain-' + (Get-Date -Format 'yyyyMMdd-HHmmss') + '.txt')
& $pros terminal --backend solo --output $log
```

lsusb only lists devices. With only the Brain connected by PC USB, automatic terminal selection should choose its user port. If it requests a download-channel transfer, stop and correct the connection/port selection. You may use `& $pros terminal COM7 --backend solo --output $log` only if lsusb identifies COM7 as the direct BRAIN user port; COM7 is an example, not an observed assignment. --raw/solo are not workarounds for wireless channel switching. Stop terminal with Ctrl+C before an upload or reconnect.

## Restore the real competition program to slot3

Do this after mode delivery is established with the probe. It overwrites the probe currently in slot3. Use direct Brain USB and no automatic run. Keep the robot stopped and prepare the clear area before any later manual launch.

```powershell
Set-Location 'C:\Users\vadla\Downloads\2474V-LemLib-2E'
$pros = Join-Path $env:USERPROFILE 'AppData\Roaming\Code\User\globalStorage\sigbots.pros\install\pros-cli-windows\pros.exe'
$env:APPDATA = Join-Path (Get-Location) 'work\modeprobe-followup\pros-state'
New-Item -ItemType Directory -Force $env:APPDATA | Out-Null
# Verify the unchanged, previously clean-built competition program and root binaries.
node .\tools\analyze_modeprobe.cjs
if ($LASTEXITCODE -ne 0) { throw 'Source/binary verification failed; do not upload' }
& $pros lsusb
& $pros upload --slot 3 --name '2474V' --after none
if ($LASTEXITCODE -ne 0) { throw 'Upload failed; do not launch' }
$log = Join-Path $env:USERPROFILE ('Downloads\AutonExecV2-DirectBrain-' + (Get-Date -Format 'yyyyMMdd-HHmmss') + '.txt')
& $pros terminal --backend solo --output $log
```

The validation uses the saved Interface2 / Calibration0 / Alliance0 competition build. It fails if the current source or bin files no longer match that known build. If a rebuild is needed, close terminal first and use:

```powershell
Set-Location 'C:\Users\vadla\Downloads\2474V-LemLib-2E'
.\tools\build_pinnacle.ps1 -Clean -Interface 2 -Calibration 0 -Alliance 0
if ($LASTEXITCODE -ne 0) { throw 'Build failed; do not upload' }
```

A rebuild changes timestamps and binary hashes: do not overwrite the original evidence manifest just to pass the analyzer. Review the new build separately before upload. Interface9 is calibration-only, not the powered school autonomous build.

After restoration confirm slot3 displays2474V, not ModeProbe. Establish intended physical startup lift height before launching; do not tare/home P16 at mode entry. In supervised normal match Timed Run expect AUTON EXEC V2, real enabled AUTON status, MODE DISPATCH AUTON, then SCHOOL PRELOAD EXEC V2. Observe the preserved school movement sequence and stop for incorrect movement/clearance. Test field disable/A and normal driver handoff. If using a real field, connect field control, ordinary Run while disabled, then let the field enable autonomous. Do not use Timed Run at the official field to substitute for field control. Remove PC connections for actual competition and follow event staff procedure.

If status remains0 or5, do not force a call to autonomous, press a custom trigger or change software mode bits. Capture the probe comparison and use the known-good controller/field tests in REPORT.md. No claim of repair is supported until legitimate enabled-autonomous activation is observed.
