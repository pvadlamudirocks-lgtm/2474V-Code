# Minimal-intervention runtime — 2026-12-04

## Outcome

This increment preserves the preceding urgent passive-recorder patch and the published Motor Fault Tolerance checkpoint. It makes three small runtime changes, reusing existing paths and adding no task or recovery state machine:

1. Optional `motor_health::publish` is now observational only. It publishes raw faults, flags, validity and correlated feedback without calling `danger` or changing a control latch. Actual drivetrain health checks and mechanism-adapter health still read faults and reject/latch valid electrical reports. Thus terminal/recorder presence cannot become a second electrical-control owner. A diagnostic record is not presented as healthy merely because it no longer revokes control.
2. Failure to configure drive gearing now selects the same feedback-unavailable/direct-voltage arcade fallback already used for units/tare/encoder errors, instead of aborting all startup. Both groups still receive the same blue/rotations/tare setup attempts. Untrusted encoder scale disables position braking, heading-assisted feedback navigation and autonomous odometry startup; no scaling or tuning is invented. Fresh critical motor-health/zero checks still precede power.
3. A temporary `control lock timeout` can use the existing driver recovery path: reacquire required locks, confirm all zeros/brakes, fresh health, controller/mode/emergency checks, then neutral rearm. Persistent contention, failed stopping or electrical faults still refuse. The existing three recoveries per driver period remain; no infinite retry/oscillation, autonomous recovery or re-homing is added.

Routine driver-entry/rearm health uses the non-capture health check, avoiding extra diagnostic current-limit queries and repeated entry-format logs. Actual fault/current/temperature health checks remain. The previous urgent patch already made an invalid diagnostic current-limit read informational and separated Interface9 passive recording from powered ownership; these fixes remain intact.

**Powered operation with the reported persistent P2/P3 fault2 is not restored or qualified.** This task does not manufacture evidence that those reports are harmless. P14 alone does not globally revoke healthy drivetrain ownership; it rejects the coordinated lift and allows verified mechanism quarantine/drive-only operation. An unknown/unconfirmed mechanism stop can still require a global stop.

## Historical comparison and fault decision

Read-only source comparison uses current local EZ source and prior LemLib commit `e042282969a7b6606201c83f34c71656db6230fc`, not an assumed GitHub HEAD. That older LemLib `native_health` rejected `bits&~7` and therefore admitted bit2 (subject to its other conditions). Lift diagnostics separately allowed baseline P14 bit2 at a6000mV cap. The subsequent continuity audit removed both allowances; Motor Fault Tolerance added observer/control per-port sticky latches. EZ's `src/drive_diagnostics.cpp` reports motor faults/flags in an observer without using them as its driver veto. This explains why older programs can rotate the same robot when the newer program refuses. It does not qualify an electrical exception.

Both installed PROS headers define fault1=over-temperature,2=H-bridge fault,4=motor over-current,8=bridge over-current;6=2|4. Flags are separate;64 is undocumented status information and is not treated as an electrical fault. Actual installed `libpros.a` disassembly from EZ/PROS4.1.1 and LemLib/PROS4.2.1 shows `motor_get_faults` calls `vexDeviceMotorFaultsGet` and returns the value without bit remapping. Evidence is retained in `work/urgent-driver-api-ez-4.1.1.txt` and `work/urgent-driver-api-lemlib-4.2.1.txt`; historical mask excerpts in `work/minimal-runtime-historical-fault-policy.txt`. The prior urgent report documents the source/library comparison and physical procedure; it is not repeated as a new hardware investigation.

User evidence: P2/P3 faults2 flags64 errors0, P14 fault2 after initialization, init drive/odom/mechanisms1, ownership revoked around2357ms; functioning EZ output; logging with zero drops/failures. No new physical measurements or firmware-defect confirmation were provided. Successful API calls and rotation neither prove a damaged component nor establish that an H-bridge report is benign. The proportional decision is to remove the redundant observer latch but preserve control-health electrical rejection. Control-confirmed electrical latches still require deliberate restart after diagnosis/repair; a later zero report is not automatic permission to repeatedly power a possibly faulted motor. No current/thermal limits are increased, firmware protection disabled or motor-power retries added.

## Diagnostic and optional-subsystem independence

The existing serial writer alone performs terminal writes, after releasing the bounded queue mutex. Producers format at most1024 bytes and take0; full/contended queues drop evidence rather than wait for a terminal. Optional serial/task failure and queue drops do not gate outputs. Existing recorder and screen tasks remain lower priority and single-owner; optional snapshots/display locks take0 and skip unavailable updates. Observer sampling still uses SDK device reads on shared hardware; absolute real-time isolation and CPU/SDK contention are not physically proved by host tests. No claim of zero diagnostic overhead is made.

Manual voltage driving does not require distance/Optical sensors, usable odometry, IMU/trackers, working display, recorder, keyboard or terminal. Invalid odometry removes heading assistance; invalid drive feedback removes position braking via existing arcade fallback. Optional startup discovery/IMU work is bounded and can delay initialization, but its failure does not deny manual drive. Required safety-monitor and competition-service task failures remain blockers. No new requirement is added.

Driver mechanisms remain independent of drivetrain where stopping is known: failed lift/controller health quarantines the lift, and a healthy manual Toggle can retain B/X output under the already verified known-claw/zero/ownership gates. A coordinated three-motor lift is not silently reduced to two motors. A failed Toggle does not re-home/re-arm a lift with an uncertain reference. Broader automatic mechanism recovery is intentionally not introduced on the eve of competition. Existing mechanism sensor/travel/speed limits and all normal controls are unchanged.

Passive Interface9 free recording and Brain controls from the urgent patch remain. Without field control or autonomous mode, no motor owner and valid odometry permit sensor recording even if powered control is rejected. `:free` Enter, then Space or released/new R2 marks. Observe `access=PASSIVE_NO_OUTPUT`. The observer does not command motors or clear faults. Normal initialization still performs its existing zero/home/claw setup; this is not a new actuator-free initialization program. Missing/raw-invalid feedback is marked invalid, not fabricated. Powered and passive sessions remain separated.

## Conditions still preventing driver movement

| Condition | Behavior and reason |
|---|---|
| Missing/wrong drivetrain device; initial zero ACK fails | Startup cannot establish controllable/stopped drivetrain. Physical inspection is required |
| Required safety/competition task creation fails | No monitored exclusive output service; authority cannot safely start |
| Mechanism zero/stop cannot be confirmed during startup, entry, recovery or quarantine | Unknown energized mechanism or load cannot be declared safely isolated; stop globally |
| Actual field-disabled or autonomous state | Driver must not compete with field disable or autonomous owner |
| Interface9 connected to field/competition control | Calibration-only build intentionally cannot be used as a competition powered program; normal Interface8 is separate |
| Disconnected/invalid controller, A held, or invalid main joystick data | Output zero and neutral rearm; no stale commands or emergency override |
| No neutral rearm yet | Prevent unexpected restart at displaced sticks after startup, loss or recovery |
| Valid critical drivetrain fault2/8/unknown bits, inconsistent thermal report, or existing electrical latch | Genuine SDK protective report remains unresolved. P2/P3 reports still meet this condition |
| Drive temperature at/above65C; invalid/negative temperature; measured current above existing2500mA bound | Existing protections unchanged;50C warm warning/FW limiting is not an automatic65C stop |
| Critical health read not recovered by existing bounded fresh-read/zero path | Do not infer hardware control from stale/cached data. Invalid optional diagnostic fields alone are informational |
| Failed drive/brake write or stop ACK; lock cannot be reacquired | No safe serialized output/stop. Existing recovery attempts verified zeros before rearm |
| Heartbeat older than100ms | Motor writer stalled; stop, then existing verified recovery/neutral if the loop returns |
| Existing three recovery cycles exhausted in current driver period | Avoid repeated fault/restart oscillation. A deliberate later driver-mode entry requires fresh checks; not an irrevocable software fuse |
| Conflicting native/autonomous output not yet quiescent | Preserve exclusive motor ownership; no concurrent motor writers. Existing native-drain limitation remains documented |

Lift home, distance classification, Optical color, terminal, dashboard and recording are not prerequisites for ordinary drive-only entry. Mechanical travel limits still restrict their mechanism. Autonomous separately requires valid localization, route/clearance/mechanism prerequisites, ownership and its existing qualification gates; no blind autonomous continuation or authorization unlock is added.

## Validation and preserved evidence

`tools/test_minimal_runtime.ps1` passes the actual extracted encoder-setup block for six side/setup failure cases plus existing passive/rapid/motor/runtime/adapter/sampler suites. Actual runtime tests now prove driver entry/output/monitor survives failed optional localization/mechanism availability when stops are verified; recoverable lock contention resumes only at verified zero; persistent lock, fault2, autonomous mode and disconnected controller refuse recovery. Another actual-runtime injection proves an optional observer fault record does not change ownership, then the same fault from critical health rejects/stops. Control-confirmed masks2/6, thermal/current, failed zeros, asymmetric/simultaneous failures and autonomous veto remain tested.

`tools/test_pinnacle_focused.ps1` passes driver65,025 joystick pairs/65,365 assertions, logger1/9, all calibration menu modes, native plan/navigation and geometry/shadow/preload boundaries. Queue tests cover absent terminal/writer, saturation, truncation and lock contention. Host mocks/static contracts do not qualify hardware timing or actual motion.

Clean native Interface9/Calibration0/Alliance0 PROS compilation and linking passed; `work/minimal-runtime-interface9-build.txt`. Current source and binaries are preserved in `work/minimal-runtime-interface9/manifest.json` plus binaries. Existing uint8-to-bool narrowing warnings remain; no native compile/link failures. The initial new host-only startup fixture missed `<initializer_list>`; that fixture was fixed and final suite passed. Earlier failed transcript is retained, not labeled final success.

The timestamped backup `backups/minimal-runtime-20261204-165035/current-project.zip` contains1087 actual files including the uncommitted urgent patch, prior source/tests/reports/build evidence and saved calibration binaries; its manifest records each pre-edit SHA/size. It excludes downloaded compilers/caches and redundant large historical backup archives, which remain local untouched. Archive SHA256: `812A2B4E8E4F6B56B09070DE72D4857665E813E3E04439797A31F43E2FC1FFB1`. No completed evidence is deleted; generated extraction files now represent current source and their prior versions are in the backup.

Only3 runtime source/header files changed in this increment: `src/robot_runtime.cpp`, `include/motor_health.hpp`, `include/continuity.hpp`. Tests, extraction tooling, new `tests/manual_startup_test.cpp`, `tools/test_minimal_runtime.ps1` and documentation are supporting changes. `work/minimal-runtime-changed-files.csv` and `VERIFICATION.json` provide exact hashes/inventory. Drivetrain math, PID/tuning, chassis/odometry, mechanisms, driver controls, autonomous authorship, V8, firmware/library files, passive-recorder/dashboard implementation remain byte-identical to the immediate pre-edit snapshot except those explicit runtime integration edits. The original EZ reference remains read-only; no upload, Git commit or remote change occurred.

## Physical blocker and next step

Persistent P2/P3 electrical reports still prevent powered driving; P14 requires lift investigation. Use the prior urgent report's powered-off cable -> known-good matching motor -> known-good port comparison and save passive readbacks with physical identities. Mechanically support the lift, keep the robot disabled and disconnect battery before rewiring; do not repeatedly energize flagged motors. If the report follows a motor/cable, inspect/replace that component; if it remains with a Brain port, investigate the port/Brain/firmware with qualified support. This distinguishes hypotheses; it is not a guarantee of electrical safety. Existing EZ rotation is not a substitute for the isolation test.

After resolution, deliberately restart once, confirm valid fault-free health, neutral rearm, A, disable and actual stopping in supported/unloaded tests before normal driving. Interface9 is for standalone calibration. Competition uses the deliberately selected normal Red/Blue Interface8 build and only existing qualified autonomous options. No physically unqualified feature has been enabled by this patch.
