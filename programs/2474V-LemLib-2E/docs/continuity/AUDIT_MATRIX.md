# Match continuity audit matrix

The machine-readable interruption inventory indexes every owned-source line containing a return/break/continue, fault/owner assignment, control acquisition, task construction, cancellation or stop/write call. Normal returns are included; this is a source-coverage index, not a claim that every indexed line is a reachable global stop. Group rows describe the reviewed runtime contracts and current build reachability. SDK internal error/allocator paths are an explicitly unresolved binary boundary.

## G01 — Competition dispatcher

Source: src/main.cpp:21; indexed lines: 3.

Effect: Sequential persistent dispatcher; callbacks publish generation/mode. Old routine must return before the next owner starts.

Justification: Required exclusive ownership; prevents task deletion while holding application locks.

Recovery: Hardware mode is checked at each write; normal routine cleanup cancels/drains.

Implemented/proposed: Preserved; do not start a competing driver worker to evade a stuck native owner. Required service creation checked.

Evidence: full matrix/interlock; runtime mode injection

Remaining risk: Native routine/hardware call may delay driver entry; physical transition timing required.

## G02 — Driver lease and owner revocation

Source: src/robot_runtime.cpp:497; indexed lines: 9.

Effect: 100ms driver lease; autonomous mode/controller/health/deadline stops.

Justification: Stale commands and unknown feedback must not persist.

Recovery: Existing monitor revokes and confirms stops. Only driver heartbeat/read errors can rearm with verified health and zero plus neutral.

Implemented/proposed: Bounded background lock attempts; heartbeat no longer requires a new driver period when safely recoverable. Deadline unchanged.

Evidence: continuity actual monitor 100/101ms, wrap, contention; interlock

Remaining risk: 50ms electrical polling and SDK latency need measurement.

## G03 — Driver output recovery

Source: src/robot_runtime.cpp:1069; indexed lines: 12.

Effect: Only output-write/brake, heartbeat and telemetry-read stops are eligible. Three recovery cycles per period remain.

Justification: Avoid repeated fault/recovery oscillation; never auto-clear electrical/mode stops.

Recovery: Stop both sides/mechanisms, fresh electrical health, fresh lease, A/controller/mode, zero/brake acknowledgement then caller neutral rearm.

Implemented/proposed: New explicit cause whitelist and bounded locks; rejected/accepted attempts retained in RAM.

Evidence: continuity real recovery injection; driver exhaustive

Remaining risk: Repeated write failures or exhausted budget require a new deliberate period/repair.

## G04 — Zero/write/brake acknowledgement

Source: src/robot_runtime.cpp:92; indexed lines: 34.

Effect: Any unconfirmed zero or brake acknowledgement revokes all authority.

Justification: Cannot assert hardware is safely stopped from a failed API result.

Recovery: Existing monitor retries serialized zero only; keeps fault latch until explicit verified rearm.

Implemented/proposed: Added pending-stop service and between-side owner/fault checks.

Evidence: continuity left/right/brake/zero/between-side injection; native guard

Remaining risk: Firmware API can block; unknown physical output requires disable/power isolation.

## G05 — Native cancellation barrier

Source: src/robot_runtime.cpp:477; indexed lines: 30.

Effect: cancelAllMotions then synchronous maxSpeed0 turn obtains/releases native motion mutex.

Justification: Cancellation flag and isInMotion are not a task join.

Recovery: Keep motor authority revoked while old writer drains.

Implemented/proposed: Preserved; no safely proven bounded replacement in current public API.

Evidence: firmware disassembly requestMotionStart/cancelAllMotions/endMotion/turnToHeading; native guard

Remaining risk: Indefinite native mutex acquisition remains a blocker for worst-case handoff guarantees.

## G06 — Drivetrain electrical and health

Source: src/robot_runtime.cpp:114; indexed lines: 14.

Effect: Bit2 H-bridge, unknown/driver-overcurrent flags, invalid read, thermal/current limits and native configuration guards.

Justification: Genuine electrical faults cannot be treated as ordinary warm operation.

Recovery: Electrical/thermal/current requires repair/cool-down and explicit fresh entry; isolated read failure may recover after a valid re-read and verified stop.

Implemented/proposed: Corrected pre-existing bit2 allowance; drive-only checks on manual entry and every50ms in existing monitor, independent of odometry/lift.

Evidence: continuity per-port 2/8/16, transient read, temperature/current; actual source extracted

Remaining risk: P2/P3 fault2 now blocks powered control until physically resolved. Polling latency unmeasured.

## G07 — Odometry/encoder/IMU health

Source: src/robot_runtime.cpp:591; indexed lines: 10.

Effect: Loss of signed ports/gearing/units, finite encoder/IMU/tracker state invalidates navigation.

Justification: No blind autonomous continuation without pose; manual direct arcade can remain available.

Recovery: Driver disables heading assist and falls back on invalid position feedback for remainder of period. Autonomous stops.

Implemented/proposed: Preserved existing degradation; events retained in RAM.

Evidence: focused geometry/shadow; exhaustive driver; native cases

Remaining risk: Invalid/stale but plausible sensor data requires independent physical measurements.

## G08 — Driver controller and rearm

Source: src/driver_runtime.cpp:46; indexed lines: 14.

Effect: Disconnected/invalid axes/buttons or A suppress output; neutral rearm required.

Justification: Preserve emergency/controller-loss protection and original drive calculation.

Recovery: Reconnect/A release then valid neutral. No nonzero output on startup or recovery before neutral.

Implemented/proposed: Control math unchanged; added occurrence accounting only.

Evidence: 65025 pairs/65365 assertions; A/controller/mode runtime recovery cases

Remaining risk: Controller/USB latency and real reconnect need hardware acceptance.

## G09 — Mechanism quarantine

Source: src/robot_runtime.cpp:1133; indexed lines: 15.

Effect: Faulted combined mechanism session stops lift and Toggle; unconfirmed stop blocks drive.

Justification: Retaining drive is safe only when every failed mechanism output is confirmed zero.

Recovery: Confirmed zero allows drive-only until deliberate reboot/home check. Unknown zero remains global stop.

Implemented/proposed: Always attempt both zero writes; bounded locks and RAM event; no pneumatic reset.

Evidence: continuity quarantine confirmed/unconfirmed; mechanisms suite

Remaining risk: Current combined controller cannot safely retain an independent lift/Toggle after unidentified health failure.

## G10 — Mechanism startup/reference

Source: src/mechanisms.cpp:18; indexed lines: 99.

Effect: Startup requires zero, hardware, configuration, P16 home and known claw command.

Justification: Never invent or reset a lift reference during recovery.

Recovery: Startup failure permits drive-only only after independent lift and Toggle zero acknowledgements.

Implemented/proposed: Preserved startup and no re-homing; failed ACK still blocks entry.

Evidence: mechanism sessions; runtime begin/zero tests

Remaining risk: Lift repair requires physical bottom/reference and sign verification.

## G11 — Mechanism motor adapter

Source: src/mechanisms_pros_adapter.cpp:15; indexed lines: 25.

Effect: Port/device/gearing plus electrical/temperature/current validity; hardware write error and mode rejection.

Justification: Genuine H-bridge faults and invalid critical health cannot authorize movement.

Recovery: Quarantine combined mechanisms, retain drive only after zero confirmed.

Implemented/proposed: Added adapter checks using existing lift/Toggle limits50C/2500mA; removed old P14 H-bridge diagnostic allowance.

Evidence: mechanism_safe boundary/fault tests; native compilation; mechanism sessions

Remaining risk: P14 fault2, if still present, now blocks mechanisms; physical inspection mandatory.

## G12 — Lift travel/control

Source: src/lift_control.cpp:35; indexed lines: 28.

Effect: Finite reference, travel bounds, target qualification, update gap/deadline, settled/hold state.

Justification: Mechanical limits and qualified loaded motion remain required.

Recovery: Stop; faulted target cannot silently restart. Driver manual handling remains existing policy.

Implemented/proposed: No gain, limit, height, speed or timeout edits.

Evidence: lift/mechanisms; focused400deg boundary

Remaining risk: 400deg/401.7 historical conflict stays unresolved physically; no increase.

## G13 — Native/recorded diagnostic routes

Source: src/robot_runtime.cpp:727; indexed lines: 374.

Effect: Route entry, home/health, per-stage service and current/timeout guards; V7/V8/recorded tests.

Justification: These are supervised diagnostic variants, not normal Interface8 competition routes.

Recovery: Abort and cleanup; no guessed continuation after clearance or pose loss.

Implemented/proposed: Checked locks; legacy P14 bit2 exception removed. V8 coordinates/tuning preserved.

Evidence: full authoring/candidate/native suites; four native variants

Remaining risk: Legacy trace current/thermal policies are not competition qualification.

## G14 — Pinnacle executor safety

Source: src/pinnacle_executor.cpp:5; indexed lines: 53.

Effect: Validation, startup settling, shared/stage budgets, clamp/release/loader/current-clearance gates.

Justification: Collision/scoring interlocks cannot be skipped for continuity.

Recovery: Finish guard stops remainder; optional future recovery route must be independently qualified.

Implemented/proposed: Retain scored milestone in RAM when later stage fails; no recovery trajectory enabled.

Evidence: 138 offline checks + continuity score-retention test

Remaining risk: All route/field/preload approvals remain false.

## G15 — Curved navigation/chaining

Source: src/pinnacle_navigation.cpp:59; indexed lines: 46.

Effect: Qualified path projection/regions/progress, lift clearance, chain compatibility, endpoint and timeout.

Justification: Straight-line/historical maximum clearance is insufficient.

Recovery: Stop on lost current clearance; stationarity retained at scoring/loader/localization.

Implemented/proposed: Preserved all motion/overlap/chain logic.

Evidence: 32 navigation checks; focused tests

Remaining risk: Surveyed paths/regions and swept envelope remain physically unqualified.

## G16 — Optional distance/shadow versus required docking

Source: src/robot_runtime.cpp:1503; indexed lines: 14.

Effect: Missing/unqualified/unreliable optional range produces skip/proposal-only; service/ownership/stationarity failure is fatal.

Justification: Optional sensor absence must not become a robot dependency; unsafe state must still stop.

Recovery: Use original odometry when optional sensor rejected; required docking still aborts.

Implemented/proposed: Preserved no-apply gate and independent preload-only architecture.

Evidence: geometry/shadow; offline required/optional docking fixtures

Remaining risk: No correction or inferred field coordinate is authorized.

## G17 — Optical automatic Toggle

Source: src/optical_toggle.cpp:13; indexed lines: 9.

Effect: Absent sensor/classification error/timeout cancels automatic request, never autonomous timed Toggle.

Justification: Driver-only, manually overridden and physically unqualified by default.

Recovery: Manual B/X takes priority; autonomous returns before sensor I/O.

Implemented/proposed: No automatic enable or autonomous algorithm changes.

Evidence: Optical Red/Blue/default, API and 395ms timed Toggle suites

Remaining risk: Mount/classification/stopping accuracy still unqualified.

## G18 — Bounded logs/display/calibration

Source: src/telemetry_queue.cpp:23; indexed lines: 100.

Effect: Full/truncated/contended queue drops records; isolated writer may block; screen/menu snapshots use take0.

Justification: Background diagnostic failure must not own motors.

Recovery: Drop counters/RAM fault ledger remain; no terminal dependency for control.

Implemented/proposed: Specific optional-task failure IDs; dashboard event row; bounded control fault emitter.

Evidence: rapid queue saturation, absent writer, mailbox, projection and analysis suites

Remaining risk: SDK screen/write calls may stall their task; hardware CPU/stack high-water not measured.

## G19 — Task creation/resources

Source: src/main.cpp:68; indexed lines: 2.

Effect: Monitor/competition service allocation failure blocks powered acquisition; optional task failure remains local.

Justification: Never authorize motion without the required safety/dispatch service.

Recovery: Required failure requires restart/repair/resources; optional failure retains drive.

Implemented/proposed: Check actual PROS task_t handles after construction; no task deletion/replacement writer.

Evidence: native API compile; source coverage; task optional mock

Remaining risk: Constructor allocation exceptions/internal SDK task failure cannot be fully simulated offline.

## G20 — Locks/order

Source: src/robot_runtime.cpp:59; indexed lines: 60.

Effect: All66 application control guard sites check acquisition; foreground actuator/control5ms, monitor/optional observation0ms; no give when unowned.

Justification: Never proceed with data/hardware as if a failed acquisition succeeded.

Recovery: Foreground failure revokes authority, pending stop retries under the existing locks; monitor skips expected contention.

Implemented/proposed: Removed application TIMEOUT_MAX wrapper; no new actuator task.

Evidence: actual guard contention/mode/ACK tests; static unchecked-lock audit

Remaining risk: 5ms bound needs load qualification. Hardware/native calls inside held locks are not time-bounded by this guard.

## G21 — Plan/authorization/configuration

Source: src/pinnacle_offline.cpp:88; indexed lines: 91.

Effect: Unmeasured/unqualified plans, invalid sensor profiles, field authorization and preload independence are denied.

Justification: No calibration value or legal external clearance signal may be fabricated.

Recovery: Remain locked until separate measured qualification.

Implemented/proposed: Preserved configuration bytes; no loader delay/controller signal substituted.

Evidence: focused gate/geometry tests; plan fixtures

Remaining risk: Official competition clearance process/field survey remains separate qualification.

## G22 — Pure helpers/adapters/caller contracts

Source: src/driver_pros_adapter.cpp:42; indexed lines: 454.

Effect: Invalid read/write/mode and normal calculated return values propagate through their caller contract.

Justification: Not every return or break is a global abort; index includes normal exits for completeness.

Recovery: Current run_driver uses native direct policy, not the older ProsHardware driver lifecycle.

Implemented/proposed: No unrelated refactor. Indexed inline helpers have the caller reachability label.

Evidence: full/focused/diagnostics/driver matrix

Remaining risk: Static inventory cannot prove all interleavings or SDK binary reachability.
