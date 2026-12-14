# Motor fault tolerance verification — 2026-12-04

## Scope and preservation

This is an incremental change to the current `2474V-LemLib-2E` working tree, including the previously completed rapid calibration and continuity work. It does not restore a GitHub version or restart migration. The complete pre-change continuity checkpoint is preserved at `backups/motor-tolerance-20261204-100043/pre-motor-tolerance.zip`, SHA-256 `31BAE6AFC634A0C310DF748FD27207F26ADDE3343E0104F0108E69B12ABD9BFF`. That archive contains the earlier source and backup evidence. `work/motor-changed-files.csv` is the exact change inventory against its internal manifest; `work/motor-preservation.json` verifies protected files and rejects baseline deletions.

The protected byte comparisons cover V8/autonomous authorship, drivetrain tuning, heading hold math, odometry/geometry, mechanism speeds and lift logic, calibration interface, qualification configuration, build configuration, vendor libraries and firmware. Runtime fault handling and dashboard integration are intentional changes. The original EZ-Template project was not edited, fetched into, compiled or otherwise modified. No robot upload or hardware actuation was performed. No Git branch, commit or remote was changed by this fault-tolerance task.

## Installed definitions and investigation findings

Installed PROS kernel 4.2.1 `include/pros/motors.h`, not an assumed external definition, is authoritative. Fault bitmasks combine bits:

| Fault bit | Meaning | Policy |
|---|---|---|
| 1 | Motor over-temperature | Retain existing temperature protection |
| 2 | H-bridge driver fault | Electrical rejection and repair latch |
| 4 | Motor over-current | Firmware limiting remains active; safe valid current/temperature required |
| 8 | H-bridge over-current | Electrical rejection and repair latch |
| Other bits | Not defined by installed API | Unknown protective report; reject and retain raw mask |

Fault **6 = 2 OR 4**, H-bridge fault plus motor over-current. P2/P3 masks 2 and 6 remain blockers even if voltage, current and RPM appear plausible. Rotation does not disprove electrical damage. Do not bypass these reports, raise limits, repeatedly restart to force power, or substitute a benign flag interpretation.

The separate motor **flags** API defines 1=BUSY, 2=ZERO_VELOCITY, 4=ZERO_POSITION. Flags 6 means zero velocity plus zero position, not fault 6. Bit 64 is undocumented in these installed flag definitions and is displayed as unknown with its raw value. An API error/sentinel or errno makes that reading invalid; an invalid raw value of 2 is not a confirmed H-bridge report. Each API has an independent error bit and saved errno. A valid dangerous fault still wins if a different API in the same sample failed.

Earlier continuity work already removed the P14 H-bridge exception and enforced strict electrical rejection. This pass preserves that protection. Investigation found that one failed critical drivetrain health read previously could revoke global ownership. It now first attempts a bounded, confirmed-zero driver hold. Optional diagnostic reads alone do not revoke ownership; valid protective electrical reports from the sampler do latch. Existing write failures, failed stop acknowledgement, watchdog, emergency and mode-transition protections retain authority.

## Runtime policy

- **Driver transient critical telemetry read:** set the output hold before stopping; confirm drivetrain and mechanism zero writes; obtain fresh existing health checks. Retain Driver ownership only if these succeed. Require axes within the existing inclusive ±5 deadzone, mechanism buttons neutral, valid controller/mode and emergency clear. Re-arm from neutral with the current pass still zero. Old joystick, heading hold and brake targets are not replayed.
- **Bounded recovery:** at most three soft read holds in a burst; a 1000 ms quiet interval resets this budget. Persistent failure, a failed stop, a protective report or budget exhaustion follows the existing global stop/recovery path. The existing separate three write/heartbeat recovery cycles per driver period remain unchanged. Ownership revocation clears any stale soft hold; it cannot cross into autonomous.
- **Mechanism read uncertainty:** under the existing mechanism lock, confirm both lift and Toggle zero and retry at most three fresh manual/startup health passes, 10 ms apart. No homing, taring, reference reset or nonzero retry occurs. Autonomous does not continue through uncertain health using this retry path.
- **Electrical reports:** valid bit 2, bit 8 or unknown fault bits latch per motor for the current program run. A later good sample, mode transition or neutral gesture does not clear them. The OR of original fault masks remains available as `latched_mask`. Repair/inspect first, then deliberately restart; persistent reports block again. Firmware protection remains untouched.
- **Thermal/current:** existing drive warm threshold 50 C and stop threshold 65 C, mechanism stop threshold 50 C and existing 2500 mA limit are unchanged. A firmware motor-current bit 4 alone with otherwise safe readings is reported as CURRENT and retains the existing firmware-limited behavior. Bit 6 is never treated this way because it includes bit 2.
- **Mechanism isolation:** healthy manual driving remains possible after verified mechanism zero/quarantine. A healthy Toggle may still use the existing B/X direction and power when the lift is quarantined, the previous claw command is known, both zeros were confirmed and all driver ownership/mode/controller/emergency gates hold. The lift remains zero; Optical automatic seeking and autonomous are vetoed on this isolated path. A failed Toggle command gets a zero attempt, then its local failure latch prevents repeated nonzero attempts. Unconfirmed lift/Toggle stopping requires global interruption.
- **Limits of independence:** safely resuming the lift after a Toggle fault is not implemented; the existing combined mechanism controller/reference fault cannot simply be cleared. A lift motor loss isolates the whole coordinated lift, not just one motor. Unknown pneumatic state and unknown motor stopping are not assumed safe.
- **Autonomous:** critical uncertainty aborts the current route and preserves cleanup/score-retention behavior. There is no invented automatic route restart or continuation without verified authority, localization and clearance. Existing timed autonomous Toggle remains independent of Optical detection. All physically unqualified navigation, automatic Optical, correction and competition authorization gates remain disabled as before.

## Reduced drivetrain investigation

A pure eligibility model covers left/right authority, confirmed isolation, drag, balance, calibrated limits, manual qualification and separate autonomous qualification/localization/clearance. No-side and 2-versus-1 configurations reject; P2/P3 simultaneous loss removes the entire right side. One healthy motor on each side is only a candidate after electrical isolation, drag/balance and speed/current limits have been physically established. Equal motor counts alone do not prove controlled turning or stopping.

**There is no enabled reduced-drive output implementation.** The present four-motor writer stops when a drivetrain motor becomes unavailable. `reduced_drive_implementation_qualified=false` is explicit. Tests of eligibility are not tests of a physical limp controller. No torque cap, stall duration, clearance distance or localization tolerance was invented. Manual reduced-drive operation needs implementation plus physical qualification; autonomous needs those and independent route/localization/clearance qualification. Electrical repair remains the immediate P2/P3 blocker.

## Sampling, correlation and dashboard

`src/motor_health.cpp` uses the existing recorder task: one configured motor per nominal 20 ms pass, an eight-motor sweep nominally 160 ms. No additional task, output owner or blocking serial operation was added to motor command paths. The sampler runs even when recording is inactive. Read-only Brain rendering consumes fixed-size mailboxes. Serial uses the existing bounded queue; logs occur on sampled state changes or approximately once per second per motor and can be dropped under queue pressure. Persistent electrical evidence remains in atomics, independently of terminal availability.

Each sample includes raw device presence, fault/flag masks and independent API validity/errno, measured voltage/RPM/current/temperature/position, encoder units/cartridge readback, and timestamp. The latest intended software request, its timestamp, unit kind (1=mV, 2=RPM), and write ACK are correlated. Reversed physical ports have intended sign recorded; raw feedback is from positive-port C APIs. Request ACK is not proof of applied torque or motor health. Measurements and commands are asynchronous, not simultaneous physical samples. `response_observed` is conservative and false on rejected/invalid samples; raw RPM may still be nonzero. False does not prove the robot is stationary. Zero RPM under command is displayed as NOT MOVING, not a fabricated confirmed failure: load, holding, contact and commanded direction need physical evidence. No new unmeasured stall threshold was added.

Tap **MOTORS** at the Brain dashboard top right. All eight rows show port, F=current fault mask, L=retained electrical fault mask, decode, availability and recovery state. T/HB/OC/BOC abbreviations correspond to the table above; ? marks unknown bits. Stale (>1000 ms)/absent samples are unknown, not healthy. REPAIR LATCH dominates later raw NONE. A driver soft hold displays NEUTRAL with the fresh-health requirement. Tap BACK to restore the dashboard. Motor-page touches do not select calibration actions; normal controller mappings are unchanged. Screen layout and observer scheduling require physical verification.

| Ports | Use | Configured/observed |
|---|---|---|
| -6, 4 | Left drivetrain | Instantiated, sampled |
| -3, 2 | Right drivetrain | Instantiated, sampled; P2/P3 electrical blocker retained |
| -13, 14, -15 | Coordinated lift | Instantiated, sampled; zero/isolate as one mechanism |
| 19 | Toggle | Instantiated, sampled; existing direction conventions retained |
| 11, 12 | Legacy Flex | Reserved assignments, no operational motor instances/output added |
| 17 | Legacy arm | Reserved assignment, no operational motor instance/output added |

`src/robot_runtime.cpp`, `src/mechanisms_pros_adapter.cpp` and existing `continuity.hpp` supply precise transition reasons and retained event evidence. Per-port `MOTOR_HEALTH` records supply raw electrical cause, command and feedback. Dashboard latched masks retain simultaneous causes even after current readings clear. These diagnostics do not certify electrical repair.

## Verification and limitations

`tools/test_motor_tolerance.ps1` runs pure policy tests, actual current runtime/monitor/output/transition bodies extracted by `tools/extract_continuity_runtime.cjs`, actual mechanism-adapter health bodies, existing completed-score cleanup test, and the real sampler compiled against installed PROS C headers with fake device APIs. `work/continuity/test-source-provenance.json` records SHA-256 of the actual runtime, driver, continuity and motor modules and mechanism adapter used. This tests current source rather than a separate imitation of recovery policy; device responses and scheduler are mocked.

Coverage includes all 16 defined fault combinations, unknown bits, faults versus flags 2/6, API errno plus raw 2, latched valid 6 despite RPM, missing motors, failed zero, transient/persistent errors, thermal/current bounds, no-motion uncertainty, every mechanism port with masks 2/6, per-P2/P3 driver and autonomous entry veto, simultaneous failures, electrical latch arriving between left/right writes, mode-transition hold reset, neutral rearm, bounded recovery, isolated Toggle manual/auto veto, asymmetric and absent bilateral authority, and completed-score retention. The condition matrix lists required physical work separately.

Applicable existing GCC suites: Pinnacle full (16 suite groups), focused (including 65,025 joystick pairs and geometry/menu), Optical (Red/Blue, manual priority and autonomous veto), rapid calibration/queue/analysis, Phase6 native-output/interlock, and retired-recovery/bench. Existing source warnings, including the executor switch warning, are not new motor-fault defects. The previously documented Zig cache/toolchain failure and obsolete legacy LiveRecovery fixture remain excluded; current GCC and retirement suites are authoritative for this pass. No physical motor unplugging, electrical fault generation or real-time scheduling stress was performed.

Native evidence is `work/motor-native-final.txt`; four clean PROS variants and their SHA manifests are under `work/alliance-artifacts/{red,blue,calibration,fallback}`. `tools/verify_motor_variants.ps1` must match every saved binary and all current source/header hashes. Interface 2 is a diagnostic fallback, not a newly qualified competition fallback. Previous/intermediate build transcripts are not final release evidence. Tools: installed PROS CLI 3.5.6, kernel 4.2.1, LemLib 0.5.6 and ARM GCC 14.3.1. Final status and byte counts are recorded in the accompanying verification JSON and progress record.

The prior continuity report's native LemLib synchronous-drain limitation remains unresolved: cancellation is not a joined task barrier. Existing guarded drain/ownership protections are retained. See `docs/continuity/RELIABILITY_AUDIT_REPORT.md`; no library changes were made.

## Remaining physical blockers

P2/P3 H-bridge reports require wiring/connector/motor/Brain-port diagnosis and repair with robot safely supported and power isolated as appropriate. Do not run powered autonomous through persistent masks 2/6. Diagnose faulty motors/cables/ports individually rather than declaring them healthy from RPM. Verify intended direction, stopping/brake ACK versus actual motion, thermal/current behavior, watchdog timing under load, dashboard readability, serial queue losses and neutral rearm. Only physically safe supervised tests may establish degraded-drive isolation/balance/limits or route continuation. A disconnected motor with unknown applied output, repeated electrical faults, failed zero, missing bilateral authority or uncontrolled turning requires stopping and physical repair, not software suppression.

See `OPERATOR_HANDOFF.md`, `FAULT_POLICY_MATRIX.csv`, exact changed-file inventory and package manifest. This is offline software evidence, not robot or competition qualification.
