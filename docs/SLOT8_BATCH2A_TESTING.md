# Batch 2A next physical test — Slot 8 only

No deployment is authorized or executed by this implementation task. Slots 1–7, original Competition-Final and Driver Skills remain untouched. The following prepares a match build and performs only a dry-run check:

```powershell
Set-Location -LiteralPath 'C:\Users\vadla\Downloads\2474V-Competition-EXP-SLOT8'
powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\test_slot8_batch2a.ps1
if ($LASTEXITCODE -ne 0) { throw 'Batch 2A regression failed' }
powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\build_slot8.ps1 -Profile match
if ($LASTEXITCODE -ne 0) { throw 'Build failed' }
$BrainPort = Read-Host 'Actual direct Brain USB COM port'
powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\upload_slot8.ps1 -Slot 8 -Port $BrainPort
if ($LASTEXITCODE -ne 0) { throw 'Provenance or slot guard failed' }
```

The last command does not upload. A later explicit deployment uses the same helper with `-Deploy`; never replace it with an unguarded default-slot command. Match stays Interface 2 / Calibration 0 / Alliance 1 / TrackingGeometry 1 / PoweredMenu 0 / CompetitionProfile 0. No physical competition switch is required for genuine Controller Timed Run.

1. Confirm the intended Slot 8 identity and default match configuration, ready initialization, controller connection, healthy motors, battery and measured school starting setup. Keep the swept path clear and A stop accessible. First confirm normal Controller Run still gives normal driver and mechanism controls.
2. Optional-sensor readiness test: with power off, disconnect only the unused P5 tracker, then restart. Expect `SENSOR OPTIONAL P5 used=0 available=0` and odometry readiness if all required devices are healthy. Do not disconnect P7, P20, drive encoders or P16 for a powered test. Reconnect P5 with power off afterward. This verifies an optional dependency, not a sensor spoof or a degraded odometry mode.
3. Run the built-in Controller Timed Run on Slot 8 from the measured preload start. Do not use a custom trigger. Capture genuine raw autonomous status, session origin/limit, strict final scoring checks, preload release/retreat and return to enabled Driver Control without reinitialization. If only raw 0→5→0 occurs, preserve evidence; do not synthesize autonomous.
4. Compare `SIMPLE OP BEGIN/END` IDs and durations for wall exit, turn, staging transit, final approach, lift wait, release and retreat. Nested child time is included in parent time. Record `SIMPLE OP FAIL` and the surrounding native rejection if anything stops. Missing/dropped serial records are not proof of an operation completing.
5. The staging-only envelope is 1.5 inches/8 degrees. Wall exit, pickup and final score remain strict. A bounded 200 ms stopped re-observation may resolve a small transit error; it must not generate a corrective drive/turn. Reject and realign after a larger miss; do not continue from a displaced starting pose.
6. Confirm last nonzero autonomous output is denied at the 14,650 ms software boundary if the deadline is reached, and measure actual safe drain inside the 15,000 ms budget. Confirm A stop/disable and no stale autonomous commands during enabled driver handoff. Do not claim a physical timing guarantee solely from the host tests.
7. Keep one-stack testing separate: `build_slot8.ps1 -Profile development` preserves the 60-second non-field candidate, but actual mode loss still stops it. Return to `-Profile match` before match testing. Do not start Stack 2, chaining or Batch 2B tuning here.

Loaded lift qualification remains outstanding: measure the lowest collision-free P16 position through the existing swept path with the relevant game load. The historical 268.72-degree software floor is not newly validated by this change. Keep target 288.72 and scoring target 89.12 unchanged. Stop if clearance is uncertain; do not infer a safe minimum from software settling alone.
