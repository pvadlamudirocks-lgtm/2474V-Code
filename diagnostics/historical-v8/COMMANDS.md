# Isolated V8 build, manual upload and execution

Do not run these commands from the active LemLib folder. Nothing here uploads automatically. Diagnostic project name2474V-V8-History; proposed slot8. VERIFY SLOT8 IS UNUSED before the upload. If occupied, substitute another confirmed unused slot explicitly. Never overwrite current slot3 or an existing working backup.

## Build (already clean-compiled successfully)

```powershell
Set-Location 'C:\Users\vadla\Documents\Codex\2026-11-25\before-making-any-changes-verify-your\outputs\v8-historical-reconstruction-20261205-062203\project'
.\build.ps1 -Clean
if ($LASTEXITCODE -ne 0) { throw 'Build failed; do not upload' }
```

Ordinary pros make is the historical build method; the helper only supplies the installed PROS/toolchain paths and isolated temporary state. No Interface9 or current-project flags are appropriate. An identical repeat needs no rebuild. Rebuild timestamps/hashes will differ from the supplied Dec5 binaries.

Optional offline activation tests, with the existing host compiler available, without touching robot hardware:

```powershell
.\test.ps1
```

## Manual upload — only after verifying unused slot8 and safe historical lift/path

Close all other terminals first. Use PC USB directly to Brain, no PC USB to controller. This removes the current wireless terminal variable; it does not change historical program behavior. The historic capture did use a download-channel terminal, so this is a controlled transport change, not an assertion of exact historical USB topology.

```powershell
$pros = Join-Path $env:USERPROFILE 'AppData\Roaming\Code\User\globalStorage\sigbots.pros\install\pros-cli-windows\pros.exe'
$env:APPDATA = Join-Path (Get-Location) 'work\pros-state'
New-Item -ItemType Directory -Force $env:APPDATA | Out-Null
& $pros lsusb
& $pros upload --slot 8 --name '2474V-V8-History' --after none
if ($LASTEXITCODE -ne 0) { throw 'Upload failed; do not launch' }
$log = Join-Path $env:USERPROFILE ('Downloads\V8-Historical-DirectBrain-' + (Get-Date -Format 'yyyyMMdd-HHmmss') + '.txt')
& $pros terminal --backend solo --output $log
```

With PC connected only to Brain, automatic selection should choose its user port. If a download-channel transfer appears, stop and verify the connection/port. Do not hardcode COM3: the direct Brain port can be different. No CLI command in this procedure synthesizes autonomous. The upload uses --after none so launch remains manual.

## Execution — documented historical procedure

1. Historical program must be unloaded, with empty claw, safe full path and clearance for361.67P16degrees. Physically position lift at its verified home BEFORE program launch: this copy zeros P16 once on startup. Verify the correct slot/name. The old path reaches roughly26in left/20in forward plus robot footprint and turning envelope. Do not use today's school start/goal layout as proof of clearance.
2. Close terminal and disconnect PC entirely for the first test if isolating the wireless issue; use a phone to record Brain/controller. Power-cycle/pair if needed and wait for a stable link. Alternatively use the direct-Brain logging setup above, with cable safely managed and no PC-controller connection. Never allow the cable in the powered path.
3. Controller Programs ->2474V-V8-History ->Timed Run ->Start Match. Release A immediately after confirming: A is the runtime emergency stop. Keep robot stationary through BOOT/calibration/READY. There is no Y/R2 start button. Normal Run alone should give historical driver control, not autonomous.
4. Expect the original V8 banner, LIFT TEST START clearance361.67 score0.00, stage4 initial drive, stages5/8/10/11/12/9/2/3 and PINNACLE CLAW OPEN/TRACE COMPLETE. The original successful open was9100ms; do not require exactly that time on a changed robot. Record actual path, pose, lift, warnings, stop reason, elapsed time and operator countdown. A complete log is not physical scoring proof.
5. A or competition disable stops the test; stop immediately for incorrect motion/clearance or hardware protection. Ctrl+C ends logging, NOT robot motion. Do not drive a competition match with these historical driver controls. Use the untouched current program in slot3 afterwards.
6. If Timed Run gives no autonomous, do not call the routine from driver. Use the existing no-output probe/control tests from the previous report. If an approved competition switch/field is available, start V8 with ordinary Run while disabled, wait for READY, then enable genuine autonomous via the control equipment. That is a separate controlled activation test, not proof of which device was used historically. At an official field use field control and normal Run, not Timed Run.

## If V8 works and main does not

Repeat with the same transport/controller/launch conditions and the untouched current program. Capture SDK mode and main entry reason. Do not port the old dispatcher, startup P16 reset, route, driver code or health exceptions wholesale. Only a demonstrated launch/transport, initialization or autonomous-entry difference should become a narrowly scoped future change. This task does not modify slot3 or today's source. If the two runs receive different SDK states, first resolve the mode-delivery difference.

The archive-prescribed historical shell sequence was pros make, pros upload --slot3 --name2474V, then pros terminal piped to Tee-Object; those were instructions, not a full shell transcript of the successful trial. The safe isolated commands above deliberately change only project name/slot, upload auto-run behavior and the chosen logging transport. The autonomous activation remains legitimate Timed Run/field control.
