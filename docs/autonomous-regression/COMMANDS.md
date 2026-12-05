# Build, upload and next test

No upload has been performed. Commands below are for the operator. Close other PROS terminals before upload. Interface9 is calibration-only and must not be used for powered school autonomous.

```powershell
Set-Location 'C:\Users\vadla\Downloads\2474V-LemLib-2E'
.\tools\test_autonomous_regression.ps1
.\tools\build_pinnacle.ps1 -Clean -Interface 2 -Calibration 0 -Alliance 0
$pros = Join-Path $env:USERPROFILE 'AppData\Roaming\Code\User\globalStorage\sigbots.pros\install\pros-cli-windows\pros.exe'
$env:APPDATA = Join-Path (Get-Location) 'work\pros-cli-state'
New-Item -ItemType Directory -Force $env:APPDATA | Out-Null
& $pros upload --slot 3 --name '2474V' --after none
$log = Join-Path $env:USERPROFILE ('Downloads\AutonExecV2-' + (Get-Date -Format 'yyyyMMdd-HHmmss') + '.txt')
& $pros terminal --output $log
```

Do not run upload if the clean build failed. Rebuilding changes compile timestamps and therefore hashes; the supplied build manifest identifies the already-tested binaries. Uploading later is an explicit operator action.

1. Confirm program2474V in slot3. Prepare a clear supervised test area, correct start pose and manually established startup lift height, with emergency A/disable accessible. First validate unloaded; school coordinates are not scoring-qualified. Do not start from a driver diagnostic trigger.
2. Confirm the AUTON EXEC V2 identifier. Use normal controller Timed Run match autonomous or official field control, not Programming Skills as a substitute. Normal standalone launch is expected to enter driver and never start autonomous.
3. Capture status/callback/dispatch lines. Expected real autonomous status includes2/6/14, followed by MODE DISPATCH AUTON and SCHOOL PRELOAD EXEC V2. Confirm only one run within that enabled period. A disabled interval must stop outputs, including statuses retaining AUTON (3/7/15). A second legitimate autonomous period may run once again.
4. Observe initial move, turn, lift clearance, curved approach, lower and guarded claw release. Stop immediately for incorrect direction, clearance, electrical protection, position or mechanism behavior. Record final pose/heading/lift, stop reason, elapsed time and actual claw action; odometry alone is not physical scoring proof.
5. Verify disable mid-route stops safely, then normal autonomous-to-driver handoff preserves existing controls. Do not change tuning to hide an entry failure.
6. If logs again show status0 and callbacks0, do not force autonomous from driver. Use the isolated no-output probe below. Missing/corrupt serial evidence is a test limitation, not an authorization to move.

## Separate no-output mode probe

Verify slot8 is UNUSED before executing its upload. If occupied, choose and explicitly specify another confirmed unused slot. Never use slot3 for this diagnostic.

```powershell
Set-Location 'C:\Users\vadla\Downloads\2474V-LemLib-2E'
.\tools\build_autonomous_mode_probe.ps1
$pros = Join-Path $env:USERPROFILE 'AppData\Roaming\Code\User\globalStorage\sigbots.pros\install\pros-cli-windows\pros.exe'
Set-Location '.\work\autonomous-regression\mode-probe'
$env:APPDATA = Join-Path (Get-Location) 'work\pros-cli-state'
New-Item -ItemType Directory -Force $env:APPDATA | Out-Null
& $pros upload --slot 8 --name '2474V-ModeProbe' --after none
$log = Join-Path $env:USERPROFILE ('Downloads\ModeProbe-' + (Get-Date -Format 'yyyyMMdd-HHmmss') + '.txt')
& $pros terminal --output $log
```

Confirm MODE_PROBE_NO_OUTPUT_V1. Run the identical normal match Timed Run/field sequence and record raw status and callback counters on both Brain and terminal. No application actuator output is present. Status staying0 establishes absence of a received autonomous state during the observation; it does not explain the external cause. Real enabled-autonomous status without callback indicates an initialization/scheduler/callback investigation. If probe callbacks work but main does not, compare startup timing, exact slot/binary markers and mode sequence. A signal entirely before main initialization completes remains a timing hypothesis to test. Return to slot3 only after identifying the relevant difference; the probe is not a competition program.

## Rollback

Stop the program and preserve any new local edits first. rollback.zip contains the exact four pre-change files with their relative paths. Extract only into the active project, rebuild using the explicit Interface2 command above and upload manually to slot3 only if desired. It restores the previous autonomous defects as well; it is a preservation tool. No automatic rollback/upload is performed. pre-change-project.zip is the larger full source recovery baseline.
