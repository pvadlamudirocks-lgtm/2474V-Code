# Slot 8 Batch 2A — optional P5, tolerance policy and operation evidence

2026-12-12. Scope: EXP-SLOT8 only. No upload, GitHub push, Batch 2B, motion tuning or physical test performed by Codex.

## Recovery boundary and preserved Batch 1

This work follows `CODEX-CHECKPOINT-2026-12-12-TIMEDRUN-PRE-BATCH01-RESULTS`. Earlier history is covered by the existing handoff and is not reconstructed here.

The current Batch 1 binaries differed from the previous 95200f0 checkpoint when this task began. They were preserved before editing, rather than replaced. Verified 793-file source/header/firmware/binary/tool/test/document snapshot: `checkpoints/batch1-timedrun-pre-batch2a-20261212-054345/project-source-binaries.zip`. Its per-file SHA-256 manifest, working-tree patch, Git status and active build selection are beside it. Generated caches are not part of this recovery ZIP; required firmware and complete bin directory are included.

Local recovery commit: `67e6dda8a5d8aed6638f1920abdd5d39d96d4a45`; tag `slot8-batch1-timedrun-pre-batch2a-20261212`. Preserved match hot package SHA-256: `472DD85A7502C13EE84226BA365688F9E34EAD0A6B9F43D653AD47FAC9A7630C`; cold package: `FDBA499F9AECE5E94C3CF1E1807F9482ED8495EFF1EA29D2145C9E8B075E14F6`. This preserves the user's successful-build state; no new physical success is inferred from the files. Batch 2A uses separate branch `slot8-batch2a-20261212`.

## Implemented changes

### P5 is optional only when unused

`include/odometry_requirements.hpp` provides a small sensor-pointer membership check. `src/chassis.cpp` exposes `hw::horizontal_tracking_required()` using the configured `odometry` object passed to the actual Chassis constructor. It checks all four tracker slots, not a separately maintained Boolean. No odometry constructor argument, tracker offset, wheel diameter, motor unit or PID setting changed.

`src/robot_runtime.cpp` now requires P5 installation, direction setup and live position health only when that tracker is configured for odometry. When unused, P5 discovery/direction setup is diagnostic and cannot fail odometry initialization. Existing observational P5 telemetry remains available, including its raw invalid sentinel; healthy readings are not fabricated.

P7, P20 IMU, drive encoders/fallback feedback and finite pose remain mandatory. Removing P5 does not bypass those checks or grant output ownership. The helper intentionally reads the public configured OdomSensors object, not LemLib's protected internal sensor member; the initial compile error that caught this access mistake is retained in `work/batch2a/native-initial-failure-development.txt`.

### Lift policy centralized without new calibration

`include/lift_tolerances.hpp` is the shared source for the existing envelopes. The lower LiftControl, V8LiftService acceptance adapter and Routine::waitForLift now use it.

| Context | Existing target | Preserved tolerance | Preserved minimum |
|---|---:|---:|---:|
| Practice preload clearance | 119.79 degrees | ±12 degrees | 115.00 degrees |
| Practice Stack 1 clearance | 288.72 degrees | ±20 degrees | 268.72 degrees |
| Practice home settling | 0 degrees | ±10 degrees | Separate home feedback/travel safeguards retained |
| Ordinary V8 / school scoring | e.g. 38.41 and 89.12 degrees | ±4 degrees | Existing travel limits |
| Other LiftControl callers | Their existing targets | Their original constructor tolerance (normally ±2) | Existing limits |

The 200 ms settling dwell, PI gains, integral reset band, voltage caps, mechanical limits and target heights are unchanged. Home reference tolerance, negative-feedback recovery floor and lower travel stop remain separate policies. `recordedOpen` now asks the same shared acceptance predicate, including applicable minimums, rather than independently testing only absolute error. Existing school scoring targets still require ±4 degrees.

**The historical ±20/268.72 criterion is not proof of loaded physical clearance.** No new minimum is invented and no further broadening is applied. A measured loaded swept-path clearance is still required before claiming that entire accepted band is physically safe. This task centralizes the existing working policy; it does not certify the robot at the bottom of that band or add a new clearance motion.

### Intermediate transit, without a new trajectory or retry drive

New `Routine::verifyTransit` is used at exactly one active route location: the non-contact preload stand-off (`staging`). It adopts the already existing retreat transit envelope of 1.5 inches / 8 degrees. It requires stopped drivetrain and fresh valid feedback. A near miss between 1.5 and 1.75 inches, with heading within 8 degrees, can be re-observed for up to 200 ms while stopped. A larger miss, bad heading, invalid feedback, lost stationarity, disable, stop or deadline still fails. It issues no turn, drive command or odometry reset. There is no unbounded retry.

Wall exit, actual pickup, final preload pose, final Stack 1 scoring and release remain strict. Final scoring continues to require the existing 1-inch/4-degree pose checks, settled target-specific lift and stationarity. The full one-stack candidate and stage-7 preload fallback retain their complete movement sequences, positions, timeouts, speeds and lift commands. The existing stationary handoff in Routine::move is unchanged; this is not chaining or Batch 2B. Legacy HOME_FULL_T62 corrective movement policy is not enabled for school routes.

### Operation-level evidence

Routine operations now emit bounded `SIMPLE OP BEGIN`, `END`, `TARGET`, `LIFT` and first `FAIL` records through the existing nonblocking queue/capture. They include monotonic operation ID, nested parent ID, operation name, session elapsed time, operation duration, remaining budget, requested target/effective clipped timeout, and first-failure pose/lift context. Motion, lift target, lift wait, waypoint checks, pickup, release/clamp, Toggle and delay are instrumented. Native periodic telemetry and existing precise rejection messages remain intact.

Operation time includes nested waits; do not add parent and child durations together. A lift-target operation measures command submission, while lift_wait measures waiting, not the whole elapsed physical raise if it overlapped transit. Queue overflow or serial failure remains informational and must be recognized from existing LOG_STATS/capture_lost. No serial writes, new worker or blocking log wait was added to control. No claim of reduced execution time is made without physical measurements.

## Preserved competition behavior

Batch 1 main dispatch and competition_session source/header are byte-identical to the recovery checkpoint. Genuine enabled autonomous remains required without a physical-switch prerequisite. Normal Run remains Driver Control; no custom autonomous trigger exists. Default match remains Interface 2 / Calibration 0 / Alliance 1 / TrackingGeometry 1 / PoweredMenu 0 / CompetitionProfile 0, Slot 8. Match deadline stays 15,000 ms from first software-observed autonomous, with nonzero output denied at 14,650 ms for the existing 350 ms stop reserve. The separate 60-second one-stack development profile remains non-field only. Disable, A stop, native motor protection, required feedback, exclusive ownership, heartbeat and cancellation/drain are preserved.

## Files changed

Runtime/configuration interface:

- New `include/odometry_requirements.hpp`, `include/lift_tolerances.hpp`, `include/transit_policy.hpp`.
- Updated `include/chassis.hpp`, `src/chassis.cpp`: derived optional-tracker requirement only; all tuning/configuration lines retained.
- Updated `include/lift_control.hpp`, `src/lift_control.cpp`, `include/v8_lift_service.hpp`: common acceptance policy.
- Updated `include/simple_auton.hpp`, `include/t62_school_route.hpp`, `src/robot_runtime.cpp`: explicit staging-only verification and bounded operation records.

Verification/evidence:

- New `tests/slot8_batch2a_test.cpp`, `tests/slot8_batch2a_sensors_test.cpp`, `tools/prepare_batch2a_tests.cjs`, `tools/test_slot8_batch2a.ps1`.
- Updated `tests/slot8_route_mock.hpp`, `tools/prepare_slot8_tests.cjs`, `tools/verify_slot8_preservation.ps1` for the explicitly authorized differences, retaining motion/release and route-body equivalence checks.
- This report, `SLOT8_BATCH2A_TESTING.md`, progress record and collected results. Recompiled packages/build-selection metadata change as expected. Complete inventory is in `work/batch2a/changed-files.txt`.

## Verification and limitations

New focused tests cover 24,012 old-versus-centralized envelope samples; finite checks; preserved floor and real lower-controller 200 ms dwell/drift rejection; strict scoring; actual sensor-health function with P5 absent/wired, idle/active ownership, missing P7/IMU/drive feedback; actual verifyTransit implementation with acceptance, bounded stopped re-observation, excessive error, invalid service, stationarity loss and deadline; and nested operation IDs/log record bounds.

The actual-source State fixture contains a pre-existing compact line that triggers GCC misleading-indentation under -Werror; that warning alone is suppressed for this host fixture instead of changing working control logic. All other enabled warnings remain errors. Native compilation uses the project's installed toolchain/settings.

The existing Batch 1 suites are rerun for genuine raw autonomous without CONNECTED, field/development separation, repeated callbacks, driver reentry, normal Run, 0→5→0 rejection, deadline/wrap boundaries, A/disable, stale writes and native drain. Route extraction asserts the only route-body change is the explicit staging verifier; motion parameters, targets and release checks are preserved. Source tests protect unchanged dispatch/session, driver, geometry, settings and modified LemLib archive, and chassis tuning/odometry configuration.

See `work/batch2a/FINAL_RESULTS.md`, native build logs, regression logs and preservation JSON for final collected outcomes/hashes. Host tests do not physically qualify Timed Run, actual tolerance clearance, operation timing or loaded mechanism behavior. No official field or robot upload was performed in this task.

## Rollback and next action

Preserve any subsequent work before switching local checkpoints. The exact pre-Batch2A runtime and compiled packages are in the verified recovery ZIP and local tag above. To inspect/restore the prior committed working tree inside EXP only, use `git switch --detach slot8-batch1-timedrun-pre-batch2a-20261212` after saving changes. This does not deploy anything. The current-build provenance file is generated/ignored and may then describe Batch 2A; the deployment helper will reject stale evidence. Rebuild `-Profile match` on the selected checkpoint to obtain consistent provenance before any separately authorized deployment. Do not overwrite the original projects or upload an unguarded default slot.

Next action: follow `SLOT8_BATCH2A_TESTING.md` for a controlled Slot 8 comparison when deployment is authorized. Verify activation/handoff first, then P5-absent readiness, then the preserved preload route and strict scoring. Capture operation IDs/times and first failures before considering Batch 2B. Do not loosen scoring tolerances to conceal a miss.
