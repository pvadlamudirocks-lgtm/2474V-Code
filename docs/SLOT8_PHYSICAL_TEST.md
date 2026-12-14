# Slot 8 — first Timed Run test (requires separate approval)

No upload or powered test was performed during implementation. Do not overwrite Slots 1–7. Use a direct Brain USB connection for upload, not the controller wireless download channel. Identify the actual Brain COM port in Device Manager; do not guess it from old logs.

## Build and provenance dry run

```powershell
Set-Location -LiteralPath 'C:\Users\vadla\Downloads\2474V-Competition-EXP-SLOT8'
powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\build_slot8.ps1 -Profile match
if ($LASTEXITCODE -ne 0) { throw 'Build failed; do not upload' }
$BrainPort = Read-Host 'Direct Brain USB COM port, for example COM5'
powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\upload_slot8.ps1 -Slot 8 -Port $BrainPort
if ($LASTEXITCODE -ne 0) { throw 'Guard failed; do not upload' }
```

The dry run performs no upload. After separate approval, with the same PowerShell window and confirmed direct Brain port, this is the prepared upload command:

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\upload_slot8.ps1 -Slot 8 -Port $BrainPort -Deploy
if ($LASTEXITCODE -ne 0) { throw 'Upload failed; inspect the error' }
```

It invokes the installed PROS CLI with `--slot 8 --name '2474V EXP MATCH' --after none`; it does not automatically run the robot. Do not replace the guarded helper with a default-slot upload. The build is Interface 2 / Calibration 0 / Alliance 1 / TrackingGeometry 1 / PoweredMenu 0 / CompetitionProfile 0.

## Decisive first physical sequence

1. Confirm Brain Slot 8 program identity `2474V EXP MATCH`. Leave Slot 1 untouched. Verify connected controller, healthy battery, no active motor fault, correct school starting alignment/heading, existing preload/lift-home setup, and an unobstructed route. Keep clear of the lift and drivetrain. Have A stop immediately available.
2. First use normal Controller Run: after initialization and ready, confirm ordinary driver control, lift/claw/Toggle mappings and recorder remain available. Stop. This checks that normal Run does not start autonomous.
3. Select the same Slot 8 program with the Controller's built-in Timed Run. **No competition switch is required.** Wait for initialization/ready and follow the controller's own Timed Run prompts. Do not use a custom button combination. For the first activation test, disconnect PC/controller USB and wireless terminal sessions; if logging is needed, use direct Brain USB only. Record the Brain and controller screens with timestamps.
4. Expected: genuine enabled autonomous leads to `MODE DISPATCH AUTON`, `SLOT8 SESSION profile=MATCH_PRELOAD_15S ... limit=15000 stop_reserve=350`, and `SIMPLE START`. Existing Toggle startup may precede motion. The route performs the existing preload approach, release and retreat (stage 7), not Stack 1/2. A successful route may finish before the deadline; it must not repeat within that enabled period.
5. At the controller's genuinely enabled driver period, driver control resumes after safe autonomous drain, without restarting or recalibrating. If a disabled interval occurs, outputs remain stopped until enabled driver. No autonomous output may persist into driver control. Confirm ordinary driving responds promptly; record actual handoff latency.
6. In a separate safe repetition, check A stop and genuine disable. No output is authorized after either stop condition. Do not restart a failed movement while the robot is misaligned. Return to the measured starting setup for each new autonomous run.

## What to capture if it does not start

Capture `MODE STATUS`, `MODE REQUEST`, `MODE LIVE AUTON`, `MODE DISPATCH AUTON`, `SLOT8 SESSION BLOCK`, `AUTON ENTRY BLOCK`, and the first native rejection/stop reason. The status decoder is DISABLED=1, AUTONOMOUS=2, CONNECTED=4, SYSTEM=8. Enabled autonomous requires bit 2 set and bit 1 clear; CONNECTED/switch is not required by this program. Do not assume Timed Run produces a particular numeric status before measuring it.

If the trace is only 0→5→0, autonomous was never observed. Preserve that evidence; do not force an autonomous route from driver mode. If MODE DISPATCH occurs but motion does not, the next rejection identifies a separate readiness/sensor/protection/ownership/precision issue. Preserve the first reason rather than repeatedly restarting.

Measure elapsed time from logged session origin to last nonzero output and completed drain. The software denies new nonzero autonomous commands at 14,650 ms to reserve 350 ms inside the 15,000 ms budget. Confirm actual cleanup timing on hardware before competition qualification. Logging is optional and must not determine authorization.

## Development candidate (not the first test)

`powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\build_slot8.ps1 -Profile development` selects the preserved one-stack 60-second **non-field** candidate. It is rejected on official field control and still stops as soon as actual autonomous ends; it does not extend a Controller Timed Run period. It is not an approved Skills route or a 15-second match route. Rebuild `-Profile match` before any intended match test. Do not begin Batch 2 optimization here.
