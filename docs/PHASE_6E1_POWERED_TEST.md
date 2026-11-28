# Phase 6E.1: held-R2 powered native point test

Date: 2026-11-27 (America/Chicago).
Workspace: `C:\Users\vadla\Downloads\2474V-LemLib-2E`.
Baseline: the current Phase 6D2 implementation found on disk, not the earlier Phase 5C4D snapshot. No upload, commit, push, or hardware operation was performed.

## Implemented behavior

The separate `VALKYRIE_6E1_POWERED=1` build permits exactly the existing preset 1: native synchronous `moveToPoint(0,24,4000,params,false)`, maxSpeed=30, minSpeed=0 and earlyExit=0. The expected starting pose is (0,0,0 degrees); start is rejected outside 0.25 inches of the origin or 1 degree of zero. Pose is established by the existing stationary startup; pressing R2 does not reset/tare odometry or pretend that a different physical position is the origin.

Normal driving and mechanisms retain their existing path whenever R2 is released and no safety fault is latched. R2 reserves the drivetrain and stops mechanisms while held. A neutral, valid R2 release must be observed before the held press. There is one attempt per program boot, including a health-rejected attempt; a held button cannot repeatedly launch motion. A clean native return is followed by explicit zero, unbind, and driver-state reset so neutral feedback establishes new active-brake targets. Release R2 and keep controls neutral to resume normal driving after a clean return or a preflight rejection.

During motion, R2 must stay held, joysticks must remain within +/-5, A must remain released, and other mechanism/Y/UP buttons must remain released. Releasing R2, pressing A, moving a joystick, losing the controller, disabling, or entering autonomous removes native permission. The existing watchdog and output guard stop/latch failures. An interrupted or timed-out run can require restarting the program; this revision does not clear a latched safety fault to restore driving automatically. The software cannot interrupt a blocked PROS device call or certify physical stopping distance.

## Review gate and ownership

`native_review_approved=true` now records review of this narrowly scoped Phase 6E.1 integration. It is not physical fault clearance. Compile-time assertions reject the old `VALKYRIE_6C_NATIVE` powered path, non-preset-1 Phase 6E.1 builds, and simultaneous bench/shadow test modes. The default build remains normal driving with Phase 6E.1 disabled.

The existing single commissioning task executes the native call synchronously. It remains the only odometry owner and binds the persistent NativeOutputGuard to its actual task identity. The normal driver tick cannot run concurrently with that call. The watchdog retains independent zero authority through the existing output lock. Guard checks remain before/between powered side writes, with the 30/127 cap, strict health, mode/held input, 4000ms command deadline, existing 4050ms supervisory deadline, 100ms heartbeat limit and 5ms watchdog polling. Stop/return/unbind failures remain latched.

The installed patched LemLib archive remains unchanged: SHA-256 `BC918EE483D65D164E38F1741B4B4C1A7414D86C7E8CB9D767BF8976E00116FE`. Its existing source-overlay/native output implementation and guard were reviewed and reused. No stock async call, new native worker, extra odometry task or duplicate library controller implementation was installed.

## Unchanged tuning

Existing preset and gain definitions were compared directly with the new backup and are unchanged:
- Lateral: P=4, I=0, D=12; small 0.5in/150ms; large 1in/300ms; slew=0.
- Angular: P=1.5, I=0, D=8; small 1.5deg/150ms; large 3deg/300ms; slew=0.
- Existing odometry ports, signs, offsets, wheel dimensions, gearing, drift and normal driver heading-hold settings are unchanged.

## Telemetry

The existing background observer emits one short record per 100ms; no telemetry printing was added to the motor write path. The 160-byte formatting buffer rejects oversized records rather than sending a truncated command/log line. Native frames use the existing bounded atomic publication mechanism. Each record has sequence/time; the records are sampled observations, not a lossless 10ms trace.

- `6E1 CFG`: target, starting pose, cap, timeout, review approval, and requirement that motor faults equal zero.
- `6E1 P`: valid pose, native state, pose/heading, requested native millivolts, elapsed time and runtime fault. After return/rejection the retained final/native pose is used and native commands are shown as zero.
- `6E1 L` / `6E1 A`: lateral/angular PID observation count, error, P/I/D terms and `raw_est` before output clipping. PID state is read on the same native owner task once per left output attempt. Read-only protected-member pointers avoid layout casts and do not call update/reset or mutate the controller. With the exact installed 0.5.6 formula, output is reconstructed as error*kP + integral*kI + (error-previousError)*kD. This is explicitly a reconstructed value, not a newly exposed PID return. Derivative is per iteration, not per second. Native close-target logic may suppress angular output after the raw PID calculation, and final motor output is additionally capped/mixed. Observation timestamps and pose updates are not perfectly simultaneous.
- `6E1 R`: retained native state/fault, rejection reason/port/raw bits/errno, final radial error to (0,24), heading error relative to 0 degrees, settling qualification/time, and elapsed time.
- `6E1 M`: unmodified raw motor faults, temperature and current, with invalid readings reported as nan and errno.

State: 0 idle; 1 running; 2 clean synchronous return; 3 preflight rejected; 4 aborted/failed. A clean return is not proof of target accuracy. Inspect final error and settling. Rejection reasons: 1 motor fault/read error; 2 motor temperature; 3 motor current; 4 lift not safely at bottom; 5 chassis/preset/starting-pose eligibility.

Settling is observational only: first 150ms continuously observed within 0.5in radial error and 1.5deg of the original heading. It does not alter LemLib's native exit conditions. `settled=0` means no qualifying interval was observed; `settle_ms=0` in that case is not an instantaneous settle. Final position/error may be stale if a sensor failed; use validity/fault indicators.

## Genuine blockers and limits

**P2/P3 fault 2 blocks powered native testing.** `native_motor_health` still requires every motor fault word to be exactly zero, with no masks, special allowance for bit 2, fault clearing or remapping. The pre-existing bench-only bit-2 allowance is not used by Phase 6E.1. With the reported condition, a test attempt should enter state 3 and report reason=1, the first failing port, and bits=2, with no nonzero native write. Resolving the physical/firmware fault condition and obtaining zero readbacks is required before motion qualification. Responding during normal driving does not clear this blocker.

Host tests validate logic and the native guard; they are not a robot or complete PROS scheduler simulation. No measured travel, PID tuning, stopping distance, hardware timing or physical settling result is available yet. The new read-only PID trace adds bounded CPU work; real heartbeat margin and serial observation behavior remain physical acceptance checks.

## Validation results

- Full fresh ARM compilation/link and V5 hot/cold binary generation PASS for Phase 6E.1 enabled and disabled.
- Used installed ARM GCC 14.3.1, installed PROS 4.2.1 and unchanged LemLib 0.5.6 archive. The normal MSYS make launcher is blocked by this sandbox; the checked-in PowerShell fallback applies the project's existing compiler/linker flags and linker scripts directly. This is a full link, not a syntax-only claim.
- Existing LemLib header missing-field-initializer warnings remain; no library files were changed to suppress them.
- Phase 6E.1 tests PASS: exact preset, neutral release/one-shot R2, unsafe press, starting pose, all nonzero fault bits including 2, invalid health reads, held release, disable, cancellation, deadline, release between left/right writes, settling/time wraparound and PID reconstruction.
- Existing native guard tests PASS: 150 scenarios/cap sweeps, 56,007 bounded output pairs.
- Existing driver tests PASS: 65,025 joystick pairs; 65,365 total assertions.
- Existing interlock tests PASS: authorization, heartbeat, clock wraparound, deadline, contention, zero retries.
- Invalid powered preset and legacy powered macro correctly fail compilation.

Logs and generated binaries are under `work\phase6e1`; enabled output is `build-powered1-hh1`, disabled output is `build-powered0-hh1`. The ordinary `bin` outputs were not replaced by the fallback builds. Do not upload stale `bin` binaries; run the normal PROS build below before a later manual upload.

## Exact PowerShell commands

From the working VS Code PROS Integrated Terminal:

```powershell
Set-Location -LiteralPath 'C:\Users\vadla\Downloads\2474V-LemLib-2E'
pros make clean
if ($LASTEXITCODE -ne 0) { throw 'Clean failed' }
pros make EXTRA_CXXFLAGS=-DVALKYRIE_6E1_POWERED=1
if ($LASTEXITCODE -ne 0) { throw 'Phase 6E.1 build failed' }
```

Restore a normal driver-only build:

```powershell
Set-Location -LiteralPath 'C:\Users\vadla\Downloads\2474V-LemLib-2E'
pros make clean
if ($LASTEXITCODE -ne 0) { throw 'Clean failed' }
pros make
if ($LASTEXITCODE -ne 0) { throw 'Driver build failed' }
```

Reproduce the successful sandbox build and host regressions, without upload:

```powershell
Set-Location -LiteralPath 'C:\Users\vadla\Downloads\2474V-LemLib-2E'
& .\tools\build_diagnostics_native.ps1 -Powered6E1 1
& .\tools\build_diagnostics_native.ps1 -Powered6E1 0
& .\tools\test_phase6e1.ps1
```

The host test script uses the workspace-local portable GCC under `work\diagnostics\host-gcc`; no system toolchain or PROS dependency installation was performed. Its guard/native-motion test source copies are the existing reviewed cold-source implementation, not substitute test logic. The robot builds link the installed archive itself.

## First physical test instructions

1. **Do not expect powered travel while P2/P3 report fault 2.** Resolve the fault blocker first; do not alter the health check to bypass it. A blocked preflight is useful diagnostic evidence, not a successful movement test.
2. After reviewing the build and performing a separate manual upload, place the robot stationary at the intended origin, facing forward, with lift physically at the verified bottom. Clear at least the planned 24-inch forward path and stopping space. Start in driver-enabled mode, not autonomous. Keep R2 and all other buttons released and sticks neutral through calibration/READY. Confirm `6E1 CFG ... target=0/24 ... cap=30 timeout=4000 ... faults_must_be_0=1`.
3. Keep the robot at (0,0,0 degrees); do not drive it away before attempting the test. With neutral sticks and other buttons released, press and hold **R2**. The test uses one attempt per boot.
4. Keep R2 held while observing the movement. **Release R2 to stop; A is the emergency stop.** Moving either stick, another mechanism/Y/UP button, loss of connection, disable or autonomous transition also removes native permission. A safety abort may latch the runtime and require restart; do not expect immediate manual takeover during an abort.
5. Capture the `6E1` records over direct USB. Inspect state, raw fault bits, final x/y/heading, error, PID terms, requested motor outputs, elapsed time and settling flag/time. Timeout or clean return without sufficient accuracy is not a pass. After a clean return, release R2, keep controls neutral, and verify normal driver/mechanism function. Restart for another test attempt.

## Changed files and rollback

Modified existing files:
- `include/commissioning_6c.hpp` -- scoped software approval and separate Phase 6E.1 flag.
- `include/drive_diagnostics.hpp` -- native observation/result fields.
- `src/commissioning_runtime.cpp` -- reuse synchronous guarded native path from the R2 driver branch; strict fault evidence and read-only observations.
- `src/drive_diagnostics.cpp` -- bounded Phase 6E.1 background records.
- `tools/build_diagnostics_native.ps1` -- enabled/disabled build variant.

Added:
- `include/phase6e1.hpp` -- test trigger, strict fault predicate, start-pose and observation metrics.
- `include/native_pid_trace.hpp` -- read-only PID observation.
- `tests/phase6e1_test.cpp`.
- `tools/test_phase6e1.ps1`.
- `docs/PHASE_6E1_POWERED_TEST.md` (this report).

Generated logs, host executables, reference test-source copies and V5 build artifacts stay under `work\phase6e1`.

Before modifications, the entire then-current workspace (24,080 files and 1,989 directories, including previous artifacts) was backed up and every file hash verified at `backups\pre-phase6e1-20261127-121906\complete-project.zip`, with `manifest.json`. For complete rollback, extract that archive to a fresh recovery folder and validate against its manifest; do not blindly overlay it, which would retain added files. For disabling the test without rollback, use the normal clean driver build above. The read-only EZ reference and its Git state were never written.
Final reference preservation check: see work/phase6e1/reference-preservation.txt; no reference writes were performed.
