# Decisive test and exact PowerShell commands

No installation, upgrade or downgrade is required. PROS3.5.6/kernel4.2.1 and the existing ARM toolchain are retained. No command below has been run against a robot by the assistant. No V5 ports are currently connected here.

## 1. Non-actuating screen probe — shortest decisive test

This temporarily replaces slot3 with2474V-ModeMono. It cannot run the robot. It is a separate project, not today's competition program. Verify correct program/name before launch. Its already-built monolith is supplied; rebuilding is optional and takes no changes to the active project.

```powershell
Set-Location 'C:\Users\vadla\Documents\Codex\2026-11-25\before-making-any-changes-verify-your\outputs\independent-auton-cause-20261205-083458\candidates\modeprobe-screen-mono'
# Optional; the supplied candidate has already clean-compiled:
# .\build.ps1
$pros = Join-Path $env:USERPROFILE 'AppData\Roaming\Code\User\globalStorage\sigbots.pros\install\pros-cli-windows\pros.exe'
$env:APPDATA = Join-Path (Get-Location) 'work\pros-state'
New-Item -ItemType Directory -Force $env:APPDATA | Out-Null
& $pros lsusb
node .\local_identity.cjs .
& $pros upload --slot 3 --name '2474V-ModeMono' --after none --no-compress-bin
if ($LASTEXITCODE -ne 0) { throw 'Upload failed; do not launch' }
& $pros v5 cat-metadata slot_3.bin
& $pros v5 cat-metadata slot_3.ini
```

Before upload, connect PC USB DIRECTLY TO THE BRAIN. No PC USB to controller. Close all PROS/VEX terminals and device monitors. With only one Brain connected, the CLI automatically resolves its system port. If several VEX devices are attached, identify the direct Brain system port from lsusb and append it to each v5 metadata command; do not assume COM3. Do not connect a wireless terminal. This monolithic probe has no linked cold library and --no-compress-bin makes its slot_3.bin size/VEX CRC directly comparable to local_identity output. For the supplied binary:420784bytes, VEX CRC0xc77c511e (3346813214). Rebuilding changes timestamp/CRC, so use freshly generated identity output rather than that saved number.

Disconnect PC USB entirely BEFORE launching. No terminal or IDE monitor may reconnect to the controller. Power-cycle/pair Brain/controller if recovering from an existing failed session; wait for a stable radio link. On controller choose the unique2474V-ModeMono program in slot3, normal Timed Run ->Start Match, then release A. Record the Brain screen AND controller countdown on a phone from launch through autonomous and driver. No extra Y/R2 trigger.

Confirm SCREEN MODE MONO V2 - NO OUTPUT, init=1/tasks=1 and a sample count that continues increasing. Read AUTON callbacks and Enabled-AUTON samples, not everBits alone: disabled status3 also contains the AUTON bit. Both results latch after returning to driver. Record maxGap and whether SDK AUTON persists through the expected autonomous period; one short pulse is not proof of a proper15second phase. If the sample/display stops advancing or tasks=0, mark the test INVALID rather than declaring no signal.

- Enabled samples>0 and AUTON callbacks>0: legitimate mode was delivered at least once. Verify stable autonomous duration, then restore main with the same no-PC launch.
- Enabled samples>0 but callbacks=0 with healthy sampler: focus on PROS callback/SDK scheduling; retain video/counts. Main already has genuine-live-mode fallback; do not fabricate a mode.
- Both remain0 with healthy sampler: the same failure exists without application supervision, wireless terminal, serial observer or hot/cold linkage. Test a known-good controller or real competition switch/official field next. At the field start with ordinary Run while disabled, wait for initialization, then let the field enable autonomous. Timed Run is not a substitute for official field activation.
- No-PC works while otherwise identical controller-terminal tests fail: adopt no-PC/direct-Brain operation for validation; the isolated transport effect is strongly supported. Do not infer that all wireless terminals always fail; Nov28 had a successful wireless capture.

## 2. Restore actual competition program to slot3

Do not leave the no-output probe installed as the competition program. Close monitors; connect PC directly to Brain only. These commands rebuild with verified2/0/0 selection, then upload without starting motors automatically. The main binaries have already clean-built successfully in this task; if production files remain unchanged, the build lines may be skipped to use the supplied verified build. Rebuild whenever its inputs change.

```powershell
Set-Location 'C:\Users\vadla\Downloads\2474V-LemLib-2E'
.\tools\build_pinnacle.ps1 -Clean -Interface 2 -Calibration 0 -Alliance 0
if ($LASTEXITCODE -ne 0) { throw 'Build failed; do not upload' }
$pros = Join-Path $env:USERPROFILE 'AppData\Roaming\Code\User\globalStorage\sigbots.pros\install\pros-cli-windows\pros.exe'
$env:APPDATA = Join-Path (Get-Location) 'work\pinnacle\pros-state'
& $pros lsusb
$uploadLog = Join-Path $env:USERPROFILE ('Downloads\2474V-Slot3-Upload-' + (Get-Date -Format 'yyyyMMdd-HHmmss') + '.txt')
& $pros upload --slot 3 --name '2474V' --after none --debug *>&1 | Tee-Object -FilePath $uploadLog
if ($LASTEXITCODE -ne 0) { throw 'Upload failed; do not launch' }
& $pros v5 status
& $pros v5 cat-metadata slot_3.bin
& $pros v5 cat-metadata slot_3.ini
```

cat-metadata returns size, CRC and linked library metadata. For the hot/cold main program, inspect slot_3.bin's linked_filename/linked_vid and query that exact library using:

```powershell
# Replace these ONLY with the actual values returned above; no fixed library name is assumed.
$linkedName = 'PASTE_ACTUAL_linked_filename'
$linkedVid = 24  # use actual linked_vid; PROS library VID commonly24
& $pros v5 cat-metadata $linkedName --vid $linkedVid
```

Do not run the placeholder command unchanged. Default main upload uses compression. Compare returned metadata with the transfer CRC/size in the debug upload log, not blindly with uncompressed local hashes. --slot3 overrides any old project default; confirm slot3's program title2474V on the Brain, not an older slot1 entry with the same name. Neither rebuilding nor a local hash alone proves which program was selected on the controller.

## 3. Powered validation after mode delivery is established

Set up a clear supervised unloaded area and the intended physical startup lift position. Preserve the current P16 reference procedure; do not reset at autonomous entry or use historical361.67degree V8 instructions. Disconnect PC before the same normal Timed Run sequence. Confirm2474V, not2474V-ModeMono. If using direct-Brain serial capture for main diagnostics, keep PC disconnected from controller and manage the cable safely:

```powershell
$log = Join-Path $env:USERPROFILE ('Downloads\2474V-DirectBrain-' + (Get-Date -Format 'yyyyMMdd-HHmmss') + '.txt')
& $pros terminal --backend solo --output $log
```

Expected main trace: AUTON EXEC V2, genuine enabled AUTON, MODE DISPATCH AUTON, SCHOOL PRELOAD EXEC V2, then the preserved school stages. Stop for incorrect path/clearance, active protection or unexpected mechanism output. A/field disable remain mandatory. After a safe autonomous attempt verify disable and normal driver handoff. Ctrl+C only stops terminal capture, not the robot.

If mode is present but movement is rejected, record the FIRST AUTON ENTRY BLOCK / PINNACLE BLOCK / stop reason. Investigate that condition separately. If mode remains absent, do not tune coordinates, clear electrical protection, call autonomous from driver or force SDK bits. Seek the real field/known-good-controller comparison promptly rather than running another route build.

## Rollback of the tooling correction

No production runtime file changed. rollback-build-helper.zip contains the original tools/build_pinnacle.ps1. To restore it, stop development activity, preserve any newer edits and extract that archive into the active project with its relative path. The added test is inert and may remain. The rollback removes the configuration-cache protection; it is not a robot-motion fix. No firmware or library rollback is needed or justified.

