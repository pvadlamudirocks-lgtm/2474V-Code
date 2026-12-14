# Rapid calibration: physical operator handoff — December 3, 2026

This software has only been tested offline. The repaired lift, scoring heights, scoring gaps, loader poses, completion times and Brain display responsiveness require physical qualification. No upload was performed. Do not select an autonomous/Timed Run program for this workflow. Interface 9 is manual driver calibration with powered autonomous vetoed, not a motor-disabled program.

## Build once

Open PowerShell in the project. Installed PROS CLI 3.5.6, kernel 4.2.1, LemLib 0.5.6 were used. Existing project name is 2474V and configured upload slot is 3; choose a deliberate separate slot below.

```powershell
Set-Location -LiteralPath 'C:\Users\vadla\Downloads\2474V-LemLib-2E'
.\tools\build_pinnacle.ps1 -Clean -Interface 9 -Calibration 0 -Alliance 0
if ($LASTEXITCODE) { throw 'Build failed' }
```

Interface 9 includes free/guided and every legacy mode in one binary. A clean build is required when changing compile-time selectors. Red/Blue normal builds remain Interface 8; no tuning or autonomous qualification is changed:

```powershell
.\tools\build_pinnacle.ps1 -Clean -Interface 8 -Calibration 0 -Alliance 1 # Red
.\tools\build_pinnacle.ps1 -Clean -Interface 8 -Calibration 0 -Alliance 2 # Blue
```

The final multi-variant build leaves Interface 2 fallback binaries in bin. Rebuild Interface 9 before a calibration upload; do not upload the arbitrary last binary. Preserved variant manifests identify source hashes. Interface 2 existing fallback qualification stays disabled.

## Optional operator upload (not executed by Codex)

Clear and support the robot, repair/inspect lift first, disable field/competition control, disconnect other terminals, and select an unused slot. No automatic run after upload:

```powershell
Set-Location -LiteralPath 'C:\Users\vadla\Downloads\2474V-LemLib-2E'
.\tools\build_pinnacle.ps1 -Clean -Interface 9 -Calibration 0 -Alliance 0
$pros = Join-Path $env:USERPROFILE 'AppData\Roaming\Code\User\globalStorage\sigbots.pros\install\pros-cli-windows\pros.exe'
$env:APPDATA = Join-Path (Get-Location) 'work\pinnacle\pros-state'
$port = Read-Host 'V5 USB COM port (for example COM7)'
$slot = [int](Read-Host 'Confirmed unused calibration slot 1 through 8')
if ($slot -lt 1 -or $slot -gt 8) { throw 'Invalid slot' }
& $pros upload . $port --slot $slot --name '2474V CAL' --after none
if ($LASTEXITCODE) { throw 'Upload failed' }
```

P2/P3 persistent fault 2 remains visible. Strict native autonomous checks are not bypassed. Any real electrical/current/thermal/ownership/startup protection rejection must be resolved physically, not by changing the fault mask. The existing driver policy is preserved.

## Record and operate

1. With field control disconnected, use the Brain to select the CAL program and start authorized standalone driver control. Confirm the displayed mode is CALIBRATION, healthy control and plausible odometry/P16. Confirm the repaired lift's physical zero/reference using the existing startup procedure; this software adds no homing. Stop if signs or values are wrong. Existing A emergency stop, disabled handling and manual mechanism controls remain unchanged.
2. Free recording starts automatically; no menu choice is needed. Release R2 after entering driver mode, then each fresh R2 press marks a numbered waypoint. Space is an alternative while a terminal is connected. R2 is a recorder event here, not permission for powered autonomous or Match Loader interaction.
3. Tap GUIDED in the Brain footer (y254–271). The footer also provides FREE, RETRY, UNDO, REVIEW, RESET. These controls are session-tagged and only consumed in authorized standalone calibration. Normal driver button mappings are unchanged. Touch is polled at 5 Hz: use a deliberate brief hold and release; very short taps can be missed.
4. Follow the current instruction. Stationary geometry steps require stable odometry for 200 ms and all four drive RPM within the existing stationary threshold. Timing markers allow motion. Each R2 marker acquires detail on that recorder pass rather than waiting for the one-second diagnostic timer. Rejection explains invalid feedback, stationarity or debounce; the guided step does not advance.
5. Guided RETRY after a rejection clears it without discarding the previous valid step. Guided RETRY after acceptance undoes the last accepted step. In Free recording use UNDO to replace a marker; legacy modes retain their existing trial retry. UNDO steps back; RESET starts a new trial. REVIEW prints up to the last 16 accepted captures; the dashboard shows the latest accepted ID/lift and next instruction. RAM history holds 64 accepted marks, not an SD-card archive; it is cleared by restart/session end. Record/export before ending if evidence is needed. A computer is not required for manual operation or marking, but durable log evidence requires capture to a computer.
6. Lift/claw completion markers are human observations. Commanded OPEN/CLOSED is not proof of physical completion or contact. Never use motor command state as an observed clamp result. Keep hands clear and use safe manual placements, not unauthorized autonomous experiments.

Optional terminal recording, using the installed CLI's verified `--raw`, `--backend solo`, and `--output` options:

```powershell
$stamp = Get-Date -Format yyyyMMdd-HHmmss
$log = Join-Path (Get-Location) ('work\calibration-' + $stamp + '.log')
& $pros terminal $port --backend solo --raw --no-banner --output $log
# Exit terminal with its exit key (normally Ctrl+C) after stopping/disable.
.\tools\analyze_calibration.ps1 -Log $log
```

The parser preserves exactly the bytes in that saved log; this is not a claim that the CLI captures undecoded wire bytes. If node is not on PATH, add the installed Node directory or use the bundled Codex runtime Node. The analyzer never edits robot configuration. Do not pipeline terminal output through a text formatter or overwrite the original log. Keep raw failures; do not repair evidence silently.

Terminal commands start with colon and require Enter: `:guided`, `:free`, `:retry`, `:undo`, `:review`, `:reset`, `:raw=1`, `:raw=0`, `:menu`, `:mode=N`. Raw detail increases volume; turn it off after diagnosis. Optional sensor absence is not an actuator interlock.

## All sixteen legacy modes (same calibration build)

| N | Measurement |
|---|---|
|1 / 2|Preload / stack scoring gap reference and endpoint|
|3 / 4|Alliance Goal reference to safe lowering / turning|
|5 / 6 / 7|Loader extraction / before raising / before turning|
|8|Six named lift positions|
|9 / 10|Unloaded raise / lower timing|
|11 / 12|Loaded raise / lower timing|
|13 / 14|Claw opening / closing timing|
|15|Human-observed loader-clear timing (measurement only)|
|16|Known-distance trials|

Use `:mode=0` for free capture. For mode16 select `:distance=INDEX,MM` (indices 0=P8, 1=P9, 2=P10; known measured distance 20–2000 mm); take trials at measured targets and qualified lift configurations. Do not infer a zero-gap pose by driving into a goal. Optional distance guided marker is a pose record; mode16 supplies the actual range trials. All modes may be switched at runtime; no additional upload is needed. Legacy cancel/retry behavior is retained.

## Guided measurement order

Preload clearance lift → preload scoring lift → physically successful preload scoring pose → gentle/measured goal-base reference → post-score retreat → safe lowering location → safe turning location → loader collection pose → stack extraction → stack clearance lift → stack scoring lift → unloaded raise start/end → unloaded lower start/end → loaded raise start/end → loaded lower start/end → claw open start/end → claw close start/end → driver lower preset → optional distance pose.

Record several safe repeated trials, both loaded and unloaded where relevant. The analyzer pairs named poses independent of acquisition order. Positive forward follows reference heading; positive right is clockwise perpendicular. Heading differences wrap to [-180,180). Backoff is the negative forward projection, not automatically a collision-free path. Human timings include reaction delay and recorder scheduling, not measured motor-controller latency.

## Physical worksheet (leave unknown until measured)

| Item | Survey / physical measurement | Repeated capture IDs / evidence | Qualified by/date |
|---|---|---|---|
|Repair inspection, lift zero/sign, valid P16 range| | | |
|Preload clearance/scoring height and load| | | |
|Stack clearance/scoring/collection height and load| | | |
|Actual safe driver lower preset| | | |
|Goal scoring gap, contact-free reference, heading| | | |
|Current retreat distance, lateral clearance and safe lowering| | | |
|Current turn clearance with raised/lowered/claw footprint| | | |
|Match Loader clamping X/Y/heading/lift, stationary proof| | | |
|Extraction before raise/turn, current swept clearance| | | |
|Loaded/unloaded raise/lower repetitions| | | |
|Observed claw open/close completion and grip proof| | | |
|P8/P10 surveyed origin/yaw and independent range checks| | | |
|P9 front profiles at collection/preload/stack heights| | | |
|Field origin, axis orientation, surveyed transform residuals| | | |
|Actual field boundary and relevant landmarks in that frame| | | |
|Brain responsiveness, no-terminal drive, dropped/log counters| | | |

Canonical convention: inches, +X right, +Y forward, clockwise degrees, heading 0 along +Y. Field survey must establish translation/yaw against independent physical references. `motion_log::configure_field` accepts a fully surveyed frame and explicitly verified landmarks; this task deliberately supplies none. Default map is a local robot-centered view (2px/in), not verified field localization. Chassis outline uses the already measured asymmetric footprint; claw/lift swept envelope remains unqualified.

Physical acceptance: compare independent tape/square measurements with repeated odometry observations; inspect all raw validity/errors, command-vs-observed mechanism state, log drops and missing IDs. Test terminal absent/stalled and dashboard under real driving load. No software recommendation may enable distance correction, automatic Optical Toggle, full competition route or preload fallback without separate qualification/authorization.
Verified existing Node executable on this computer (if a different terminal has no `node` on PATH):

```powershell
$env:PATH = 'C:\Program Files\WindowsApps\OpenAI.CodexPrimaryRuntime.v26-1123-915-0_26.1123.915.0_x64__3k8sg7r9htsxt\dependencies\node\bin;' + $env:PATH
.\tools\analyze_calibration.ps1 -Log $log
```

This path may change after a Codex update; use the currently installed Node executable if it does. No Node dependency was installed by this task.
