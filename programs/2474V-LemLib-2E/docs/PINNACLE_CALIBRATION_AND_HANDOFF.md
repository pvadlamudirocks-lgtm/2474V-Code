# Pinnacle offline implementation and calibration handoff

Date: December 1, 2026. Project: `C:\Users\vadla\Downloads\2474V-LemLib-2E`.

## Deployment state

This implementation is software-only. **No robot upload or physical qualification was performed.** Normal driver behavior and the existing default autonomous selector (2, lift-drive overlap diagnostic) are retained. New selector 8 is separately locked by `pinnacle::config::native_review_approved=false`, an empty/unqualified plan, and an unverified coordinate frame. Sensor geometry and physical calibration values remain NaN/unconfigured. The loader confirmation procedure is disabled by default. There are no Toggle actions in the new executor.

The original project is recoverable from `backups/pinnacle-offline-20261201-205407/original-source-config.zip`. Its 788 entries were individually SHA-256 verified after creation; `manifest.csv`, Git status and HEAD are alongside it. This is the requested source/configuration backup, including libraries, firmware, documentation, tests, tools and existing source backups. It excludes recursive backup archives, compiler installations/caches and generated build directories. Existing V8 backups were not overwritten. All 628 files in `2474V_Current_Source_20261201-202546.zip` matched the working project before edits.

## Architecture and files

| File | Responsibility |
| --- | --- |
| `include/pinnacle_offline.hpp` | Hardware-free capture, range, geometry, stage, plan and port contracts |
| `include/pinnacle_config.hpp` | Distance ports, passive calibration selection, qualification gates, unmeasured geometry and plan |
| `src/pinnacle_offline.cpp` | Relative projection, range correction, docking decisions, plan validation and cycle admission |
| `src/pinnacle_logger.cpp`, `include/pinnacle_logger.hpp` | Passive PROS sensor reads, capture prompts, validity and bounded-rate terminal records |
| `src/pinnacle_executor.cpp` | Synchronous bounded execution, progress-triggered lift, clearances, release gates, handoff and shared deadline |
| `include/native_stationarity.hpp` | Unchanged pure stationarity predicate reused from the native integration candidate |
| `src/robot_runtime.cpp` | Opt-in recorder hook; new native adapter composed around existing NativePort; separate strict elevated release |
| `src/autons.cpp` | Additive selector 8 dispatch; previous route implementations/selections unchanged |
| `tests/pinnacle_offline_test.cpp`, `tests/pinnacle_logger_test.cpp` | Synthetic geometry/executor and actual logger-with-stubbed-I/O tests |
| `tools/build_pinnacle.ps1` | Installed PROS build with local CLI state; never uploads |
| `tools/test_pinnacle.ps1` | New, legacy and original candidate regression suites |
| `tools/test_pinnacle_baseline.ps1` | Runs legacy failing suites against the untouched backup |
| `tools/verify_pinnacle_preservation.ps1` | Original-file hash and protected runtime/route checks |

The candidate's complete runtime predates local changes and was not installed. Its stationarity predicate is reused verbatim. Its four suites remain executable against the original candidate files. Its transit/final-approach modules hard-code unloaded 6–24 inch geometry, 280.81-degree lift limits and home-start assumptions; these were not transplanted as measured Pinnacle defaults. The new executor follows their progress, service, corridor, native-return and stationarity patterns with explicit calibrated stage values. Existing V8 and command executors are unchanged.

No competing motor task was added. The persistent competition service remains the caller. New native execution uses existing NativePort lift service, native output authorization, emergency handling, owner checks, cancellation/drain and watchdogs. It additionally requires the existing strict supervised Timed Run mode and clean drive fault readbacks at entry and every service. Sensor-triggered stopping revokes drive ownership, zeros, cancels and drains the native writer before restoring the same authorized session. Final claw release rechecks pose, heading, lift, health and actual motor stationarity under the existing locks. The old home-release method and recorded-route release semantics are untouched.

## Preserved configuration

- Drive ports left `{-6,4}`, right `{-3,2}`; blue cartridge configuration; 450 wheel RPM, 2.75-inch wheels, 11.25-inch track width.
- Live P5 horizontal tracker: diameter 2.000, offset +2.000 inches. Live P7 vertical: diameter 1.9585, offset +1.200 inches. IMU P20.
- Lateral PID `(24,.2,12,1.5,.5,150,.5,300,3)` and angular PID `(3.5,0,10,0,1.5,150,3,300,0)` unchanged.
- Lift P13/P14/P15, feedback P16, Toggle P19, claw ADI H. Legacy reservations P11/P12/P17 retained. Stale registry offsets were not restored into the live chassis.
- New optional distance ports: **P8 LEFT, P9 FRONT, P10 RIGHT**. `uniquePorts()` statically rejects collisions with active and reserved ports; each read checks the installed device type.

P2/P3 fault 2 remains a physical blocker for the new native path. The existing legacy continuity policy was neither changed nor represented as motor-health certification. Do not clear, mask or relax faults to enable the new route. Builders must resolve or independently qualify the actual hardware condition before powered combined-load tests. No motor/cable diagnosis was invented here.

## Build and regression commands

Use PowerShell from this exact project:

```powershell
Set-Location -LiteralPath 'C:\Users\vadla\Downloads\2474V-LemLib-2E'
# Normal existing default, passive calibration off:
& .\tools\build_pinnacle.ps1 -Clean -Interface 2 -Calibration 0
# Software-only compile/link of locked new selector and preload gap logger:
& .\tools\build_pinnacle.ps1 -Clean -Interface 8 -Calibration 1
# Return generated binaries to the existing default after a variant build:
& .\tools\build_pinnacle.ps1 -Clean -Interface 2 -Calibration 0
& .\tools\test_pinnacle.ps1
& .\tools\test_pinnacle_baseline.ps1
& .\tools\verify_pinnacle_preservation.ps1
```

Always use `-Clean` when changing either build selection: make does not track changed command-line macros as source dependencies. The build script invokes the installed `pros.exe make clean` and `pros.exe make`, with `PROS_TOOLCHAIN` set to the installed `pros-toolchain-windows\usr`. PROS CLI is 3.5.6, kernel 4.2.1 and LemLib 0.5.6. CLI settings/temp files stay in `work/pinnacle/pros-state`. A sandbox-only attempt failed creating the MSYS Windows kernel object; the reviewed build outside that sandbox ran the real toolchain successfully. This was a build restriction, not a source failure.

The full test wrapper intentionally reports failure when legacy tests fail; it does not silently mark known failures as passes. `work/pinnacle/test-summary.txt`, `baseline-summary.txt` and build transcripts provide exact results. The baseline comparison is against this task's backup, not an older Git commit.

## Passive calibration selection and controls

Use `-Interface 2 -Calibration N` for passive driver calibration builds. This changes only the existing recorder's observation mode in ordinary driver ownership. It does **not** select a new powered autonomous routine. Do not enter autonomous/Timed Run while doing driver captures. No uploads are automatic; deployment is a separate operator decision after hardware inspection.

| N | Mode | Named events in order |
| --- | --- | --- |
| 0 | Original route recorder | Existing waypoint behavior unchanged |
| 1 | Preload scoring gap | Contact/physically measured zero-gap reference → scoring gap |
| 2 | Stack scoring gap | Same paired trial with stack |
| 3 | Goal retreat before lowering | Reference pose → clear before lowering |
| 4 | Goal retreat before turn | Reference pose → clear before turning |
| 5 | Loader extraction | Clamped reference pose → clear after reverse extraction |
| 6 | Loader before lift raise | Reference pose → clear before raising |
| 7 | Loader before turn | Reference pose → clear before turning |
| 8 | Lift positions | Preload clearance → stack clearance → preload score → stack score → collection → safe retreat |
| 9/10 | Unloaded raise/lower timing | Motion start → human-observed completion |
| 11/12 | Loaded raise/lower timing | Motion start → human-observed completion |
| 13/14 | Claw open/close timing | Command observed → human-observed completion |
| 15 | Loader clear timing | Clamped stack → human-observed loader clear |
| 16 | Known-distance sensor trial | Stationary observation at a physically measured distance |

R2 **rising edges** or brief Space taps capture the prompted event. Simultaneous sources coalesce into one capture. Calibration debounce is 80 ms, so sub-second mechanism timing is possible; normal recorder Space debounce remains 1.1 s. Hold/repeat behavior is not a precision timing instrument. Keyboard `c` cancels the trial; `r` starts a new trial and re-prompts its first event. Invalid captures retain the current event. A held R2 at driver entry does not capture. Session IDs reject pending markers from the previous session; the first Space after a blocked read spanning session entry may be discarded, so wait for the ready prompt and retry if no event is printed.

The logger commands no motors, claw, Toggle or odometry reset. Continue using the existing driver controls. Calibration is unavailable without valid driver ownership/readiness. A sensor failure does not fault or inhibit the working drive/lift controller. Use only passive/static observations until the hardware blockers are resolved; movement and loaded timing trials require supervised physical clearance.

### Captures and records

1. Save each terminal session to a **new timestamped filename**. Identify a trial by that log filename plus `session,trial`; event numbers begin at zero. This also distinguishes robot reboots, which reset the monotonic clock.
2. Wait for `CAL_PROMPT`. For a stationary capture, stop and allow several 200 ms samples to pass; the logger requires a continuous window of low motor RPM and small pose/heading changes. The 5 RPM / 200 ms thresholds are software observation thresholds, not independent proof of physical rest.
3. Capture event 0 and then the prompted event 1. `CAL_EVENT ... accepted=1` is the acceptance record. `CAL_INVALID` means retry the event or press `r` to repeat the whole pair. Do not use rejected captures as calibration values.
4. `CAL_SAMPLE` contains monotonic time, x/y/heading, lift position and commanded target, **commanded** claw state, raw P5/P7/P16 centidegrees, IMU degrees, raw errors, all four RPM values, raw-read completion time, validity and stationarity. `claw_observed=unknown` is deliberate: hardware has no actual-claw feedback.
5. `CAL_RANGE` gives sensor port, acquisition/end time, mm, confidence, object size, device flag, validity, first errno plus separate API error values, and operator-entered known distance. Reads are sequential, not simultaneous. Missing sensors, 9999/no-return, PROS_ERR, stale and out-of-envelope values are not interpreted as zero range.
6. `CAL_RELATIVE` reports forward/right displacement in the **first pose's heading frame**, wrapped heading difference, same-heading/lateral acceptance, positive backoff `-forward`, and event elapsed milliseconds. It never exports absolute poses as ready-to-use autonomous targets.

Continuous logging is 5 Hz plus debounced event captures, in the recorder task rather than the control loop. Timing events deliberately bypass stationarity. Their times are manual observations (including human reaction time and 20 ms observer scheduling), not invented sensor-confirmed completion times. Repeat trials and use conservative measured bounds.

### Exact physical measurements to collect

- **Scoring gap:** align at the intended scoring heading with mechanisms safely clear. Establish a gentle reference only where safe, or measure a non-contact physical zero-gap reference with a ruler. Capture reference, reverse without turning, stop at the successful scoring gap, capture again. `positive_backoff` must be positive; heading change must be ≤2 degrees and lateral residual ≤0.5 inches with current diagnostic settings. Repeat independently for preload and stack; retain failures and dispersion. Never push against a goal to manufacture a reference.
- **Goal retreats:** start at the actual scoring/release pose. Reverse straight until the robot can lower safely; record mode 3. Repeat independently for the swept volume needed before turning, mode 4. These distances are distinct.
- **Loader:** establish the actual clamping pose and preassembled stack. After teammate raises the loader and everybody confirms clearance, reverse to the physically safe extraction point. Capture modes 5, 6 and 7 separately for extraction, lift-raise clearance and turn clearance. Do not infer clearance from an elapsed delay.
- **Lift:** use mode 8 to record the six named P16 positions. These are accumulated sensor degrees, not necessarily mechanical arm angles. Do not tare P16. Independently confirm collision-free envelopes and mechanism limits.
- **Timing:** modes 9–15 record commanded/start observation and actual completion observation. Test unloaded before loaded. R2/Space completion is explicitly a human assertion; it does not prove physical success by itself. Record repeated loaded/unloaded raise/lower, claw and loader-clear durations and worst-case margins.
- **Distance:** select index 0/1/2 and enter the actual ruler-measured distance in `calibration_sensor_index` and `measured_sensor_distance_mm` in `pinnacle_config.hpp`. Rebuild mode 16. Repeat at several known distances, headings and relevant lift heights. Other absent sensors are still logged but do not invalidate the selected sensor's trial. Never use this mode to reset odometry automatically.

Capture direct USB terminal logs in the working PROS terminal, for example:

```powershell
Set-Location -LiteralPath 'C:\Users\vadla\Downloads\2474V-LemLib-2E'
$pros = "$env:USERPROFILE\AppData\Roaming\Code\User\globalStorage\sigbots.pros\install\pros-cli-windows\pros.exe"
$log = Join-Path $PWD ('work\pinnacle\physical-' + (Get-Date -Format 'yyyyMMdd-HHmmss') + '.txt')
# Replace COM7 with the actual Brain user/terminal port shown on this computer.
& $pros terminal COM7 | Tee-Object -FilePath $log
```

Keep original terminal files; annotate observed load, physical reference, field, ruler measurements and trial outcomes separately. If the terminal frontend does not forward keyboard input through a pipeline, use its normal terminal logging/save feature and R2 captures; do not change driver mappings.

## Updating geometry and authoring the route later

Body coordinates are x right, y forward; heading and sensor yaw are clockwise from +Y. Measure each sensor's optical origin `(x,y)` relative to the **odometry axle-center reference**, not a bumper corner. Set `calibrated` only after the known-distance trials agree. A lift-mounted sensor is valid only at its measured `lift` ± `lift_tolerance` with the lift settled. A closed/unknown claw blocks that sensor unless `stack_visibility_qualified` explicitly certifies visibility with the stack. A single configured height is the only allowed height in the current profile; all other heights are rejected.

For an explicit known flat-wall checkpoint, configure the wall axis/coordinate, expected beam sign, physical range window, minimum incidence, confidence, stable range spread, freshness and maximum pose discrepancy. Three distinct fresh stable readings are required. Native checkpoints are stationary only. The pure math supports a separately qualified moving gate, but the native adapter deliberately does not enable moving corrections. Range correction changes only the coordinate normal to that one wall; heading and the other coordinate are preserved. Curved goals are not flat-wall checkpoints. At heading 180 degrees a robot-left beam points global +X. Right-wall coordinate/field width and wall height remain unmeasured and unconfigured.

Docking requires a calibrated, consistently visible target, target-distance window, maximum travel, time and speed (≤30), valid geometry and stable ranges. Required-feedback docking aborts on invalid readings and cannot succeed merely because the odometry segment ended. Optional feedback can fall back only to its already authored bounded odometry approach. Sensor arrival stops/drains motion and requires stationarity; it never authorizes opening at the wrong pose. No unbounded drive-until loops exist.

Populate `config::plan` from measured profiles and readable `Stage` entries. Leave qualifications false while reviewing. Required values include preload/stack scoring gap and lift profiles, collection/safe-retreat lift, goal retreat before lowering/turning, loader extraction before raising/turning, poses, corridors, speeds, timeouts and release tolerances. Explicit stage order is:

1. Close preload, calibrated lift/turn/transit and bounded approach, strict preload score/release.
2. Reverse clear before lowering/turning, return to loader, optional known-wall checkpoint.
3. Explicit collection-open at its valid pose/lift; slow bounded clamp approach; close.
4. Hold stationary for explicit loader-clear confirmation, within its timeout.
5. Reverse extraction before raising/turning, then progress-triggered transit/raise and bounded goal approach.
6. Strict stack score/release and cleanup. No Toggle.

The adapter supports an opt-in **fresh R2 release then press during the handoff only** as human-observed loader-clear confirmation. Qualify the operator/teammate procedure before setting `loader_confirmation_enabled=true`. A held button from an earlier stage is insufficient. Default false causes a bounded timeout; there is no automatic delay fallback. This has no effect on ordinary driver button behavior.

The shared deadline is at most 15,000 ms, including startup settling and every stage. All waits service the existing owner and lift controller. Transit lift starts only after measured progress and checks the surveyed corridor continuously. Release requires bounded XY, heading, settled lift and actual drive stationarity continuously for at least 200 ms. Optional second-cycle admission is permitted only at a boundary following two completed scores, with explicit qualification, a measured conservative full-cycle duration and positive margin fitting in the remaining deadline. Otherwise the entire optional cycle is skipped.

Do not finalize JerryIO targets from today's provisional coordinates. `(61.565,-60.935,0)` remains provisional and unused by the empty plan. Resolve the 13.75×15.5-inch chassis measurement versus the original `(-7,+8.75)` reference point relative to the axle center. Verify the exact rigid reference point, offsets, field origin and frame. Practice field length 141 inches and nominal goal center distances 70.685 from left / 70.185 from bottom do not determine the missing width or complete geometry. After survey, author geometric waypoints in that verified frame, transform to the odometry center once, review headings/directions and clearance corridors, and populate stages. Do not replay an entire driver recording as the autonomous route.

## Physical acceptance and remaining limitations

- Resolve P2/P3 fault reports and confirm electrical, temperature/current, brake and encoder health. Retain all stops and ownership guards.
- Verify sensor wiring/type and ruler comparisons; characterize missing device/no-return, stack obstruction and each permitted lift height. Verify stationary feedback independently, including wheel slip and residual roll.
- Verify emergency A/controller disconnect, disable/mode transition, ownership loss, watchdog, failed IMU readiness and canceled motion cannot leave a writer active. Host tests and source review do not prove hardware scheduling.
- Qualify unloaded motion and lift overlap first; measure safe clearances and settling. Then supervised preload and one-stack cycles, including actual release and teammate protocol. Never assume a successful software trace proves scoring.
- Only after repeated conservative timings may a second cycle be enabled. Field competition remains excluded by the new native adapter's supervised Timed Run gate; any future field authorization is a separate reviewed qualification change.
- Exact physical gaps, poses, P16 targets, extraction distances, sensor geometry/visibility, mechanism timings, and competition reliability are still unknown. They were intentionally not fabricated. There is no finalized JerryIO route or qualified powered Pinnacle routine in this deliverable.
- Four legacy host suites have pre-existing failures reproduced from the backup. See the verification report. They were not “repaired” by altering working driver/mechanism behavior.

## Rollback

Keep the backup ZIP and its manifest. To inspect or roll back, extract it into a **new** sibling/reference directory first and verify its hashes. Restore only the two modified original files (`src/autons.cpp`, `src/robot_runtime.cpp`) from that backup if reverting this integration, then remove the explicitly listed new Pinnacle files from the working copy after preserving any later work. Do not restore an older Git version over the December 1 user changes. Do not overwrite existing V8 backups or modify the EZ-Template reference. Rebuild the intended selector cleanly before any separately authorized deployment. The cohesive checkpoint source package is for inspection; replacing a newer live project wholesale is not recommended.

December 3 update: use Interface 9 runtime :menu / :mode=N / :distance=INDEX,MM commands; all modes share one build. Optical raw diagnostics and alliance variants are documented in OPTICAL_TOGGLE_IMPLEMENTATION.md. Automatic Toggle is suppressed in Interface 9; no autonomous or color actuation is enabled by calibration selection.

Measured December 3 update: see ROBOT_GEOMETRY_2026-12-03.md and GEOMETRY_SHADOW_PRELOAD_REPORT_2026-12-03.md. P8/P10 measured coordinates remain unqualified. Actual distance application is disabled; opt-in shadow logging needs an explicit surveyed wall and measured validity limits, never a guessed wall coordinate. Interface 9 selects modes 1..16 at runtime. Preload-only fallback now has independent review/competition flags, all false, with no loader/distance dependency. The 401.7-degree historical target must not be used with the 400-degree native service. The last local bin build is Red Interface 8, still locked; always clean-build the intended variant before any separately authorized deployment. No upload occurred.
