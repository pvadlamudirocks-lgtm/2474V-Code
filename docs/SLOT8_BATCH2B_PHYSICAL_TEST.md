# Batch 2B candidate — review before Slot 8 deployment

No upload is performed by this task. Slots 1–7, frozen competition and Driver Skills remain unchanged. The candidate is a non-field, physically unqualified 15-second preload test; default match stays segmented.

## Exact build and dry-run commands

**Resolve concurrent work first:** the route header was externally changed after validation (B2B6R fast-linear one-stack additions) and bin packages were removed/replaced. Stop other writers/builds, review and reconcile that difference before these commands. Do not overwrite external edits or upload current binaries blindly. The exact tested source and artifacts remain separately preserved.

```powershell
Set-Location -LiteralPath 'C:\Users\vadla\Downloads\2474V-Competition-EXP-SLOT8'
powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\test_slot8_batch2b.ps1
if ($LASTEXITCODE -ne 0) { throw 'Regression failed' }
powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\build_slot8.ps1 -Profile curve
if ($LASTEXITCODE -ne 0) { throw 'Curve build failed' }
$BrainPort = Read-Host 'Actual direct Brain USB programming port'
powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\upload_slot8.ps1 -Slot 8 -Port $BrainPort
if ($LASTEXITCODE -ne 0) { throw 'Provenance/slot guard failed' }
```

This only builds and prints a dry run. After explicit review/authorization, the prepared deployment command is the same helper with `-Deploy`; it explicitly uploads Slot 8 with name `2474V EXP CURVE` and `--after none`, never automatically running the robot. Do not execute it before reviewing results.

## First physical sequence

1. Inspect the centerline and full robot/load swept envelope between the measured wall exit and staging. The new path is forward-first but its physical collision clearance is not certified by geometric bounds. Keep people out of the mechanism and travel area; A stop must be available. Begin with an unloaded clearance rehearsal before a loaded scoring attempt.
2. Verify Slot 8 program identity/configuration, normal controller Run and driver controls. Use the original start (0,0,0), original lift reference, wheel contact and measured preload setup. No changes to PIDs or offsets are required.
3. For activation testing, use native Controller Timed Run with PC USB disconnected, as in the successful physical test. If live capture is needed, use a separately verified direct Brain USER-port terminal; do not reintroduce controller wireless terminal channel interference. A genuine autonomous state is still mandatory. A competition switch can also supply genuine non-field autonomous; no switch is required and no custom button trigger exists.
4. Expected sequence: automatic Toggle startup as before; straight wall departure without turning before actual Y=4.5; `SIMPLE FAST WALL HANDOFF` with nonzero prior commands; lift target 119.79 starts; smooth curve; `SIMPLE FAST FINAL HANDOFF` only after heading/corridor and settled clearance; strict scoring stop; lower to 38.41; release at (-13.747,15.801,271.5); original retreat. No five-inch recovery or redundant point-turn-point sequence should appear.
5. Capture `SIMPLE FAST SAMPLE` (100 ms), wall/final handoff timestamps/commands, clearance hold/rejection, strict final pose, release and retreat end, plus `SIMPLE OP` timing and first failure. Check LOG_STATS/capture_lost. Nonzero commands at a software join are evidence of no commanded stop; verify minimum actual wheel speed from feedback/video before calling physical movement continuous.
6. Abort on unsafe lift clearance, wall/corridor deviation, uncontrolled turn or unexpected mechanism motion. An insufficient lift at the approach can intentionally stop/hold for at most 500 ms in the 15-second profile; repeated holds/recovery are not allowed. If a path fails, return to the original start before another trial. Do not loosen scoring or shift measured anchors to disguise a miss.
7. Compare whole-session start-to-release and start-to-retreat-complete against the segmented baseline. About five seconds is the objective, not a predicted or verified time. Record loaded endpoint error, speed through both joins, stop accuracy, lift position and stability. Confirm disable/A stop and transition into enabled driver without reinitialization or stale output. Session cutoff remains 15 s, including startup and stop reserve.

## Restore/select segmented fallback

```powershell
Set-Location -LiteralPath 'C:\Users\vadla\Downloads\2474V-Competition-EXP-SLOT8'
powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\build_slot8.ps1 -Profile match
if ($LASTEXITCODE -ne 0) { throw 'Fallback build failed' }
```

This selects the preserved segmented preload with 15-second authorization. It does not upload. The complete segmented one-stack candidate remains available with `-Profile development`, 60-second non-field profile; it is not a 15-second match qualification. No automatic promotion of the curve or Stack 1 occurs.
