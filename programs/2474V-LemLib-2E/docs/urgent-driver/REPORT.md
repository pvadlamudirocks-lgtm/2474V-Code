# Urgent driver restriction comparison and passive recorder — 2026-12-04

## Outcome and genuine blocker

The reported refusal is explained by a deliberate additional LemLib software veto: valid motor fault2 becomes a per-motor electrical latch, and the drivetrain writer/health monitor revokes Driver ownership. EZ-Template's current observer logs the same mask but does not veto drivetrain output from that report. **This patch does not restore powered movement while P2/P3 fault2 persists.** P14 fault2 also rejects coordinated lift health. Normal rotation under EZ and errors=0 establish successful API communication and observed motion, not electrical health. No evidence establishes a harmless SDK interpretation that would justify masking this fault.

Minimal completed changes remove two unrelated restrictions: a failed read-only current-limit diagnostic cannot by itself fail otherwise valid driver health, and Interface9 passive sensor recording no longer depends on powered Driver ownership or a healthy powered mechanism session. Persistent electrical protection, firmware limits, A/controller/disabled handling and mechanical bounds remain enforced. No additional powered test or upload occurred.

## Backup and original preservation

Before editing: `backups/urgent-driver-20261204-162404/project-tracked.zip`, containing the complete1069-file tracked project at checkpoint `c4622a1a0ec8eb2d99ba3d8f962d376e3ebe4e0a`. SHA256: `3477C62246E8CA95955C0048CB5A605FFF6A19D274DEA3252E495CD479092BFD`. Local untracked historical backups, downloaded compilers and caches remain untouched outside this source checkpoint. `source-before.csv`, commit and status evidence accompany the backup. This is a source/project backup rather than another recursive copy of large caches and previous archives.

Active project is `C:\Users\vadla\Downloads\2474V-LemLib-2E`. Actual original source, installed headers and static library were read at `C:\Users\vadla\Downloads\2474V Startup Recovery`. Its source/header/firmware SHA hashes are captured and rechecked; no original file, branch, index, library, build or upload was modified. No Git commit or push was performed for this patch; the published checkpoint remains intact.

## Exact current-source comparison

| Path or restriction | Working EZ-Template reference | Current LemLib | Action / relevance |
|---|---|---|---|
| Installed stack | EZ-Template3.2.2, PROS4.1.1, LVGL8.3.8, Okapi5.0.0 | LemLib0.5.6, PROS4.2.1, liblvgl9.2.0 | No dependency changes |
| Ports | Left-6/4; right-3/2; IMU20; trackers7/5 | Same drive/sensor ports | Preserved |
| Motor construction | `src/main.cpp` ez::Drive numeric600 and600/450; actual `patches/EZ-Template/drive.cpp` port-only Motor(abs(port)) then reversal | `src/chassis.cpp` explicitly blue/rotations; initialize explicitly sets blue, rotations and tare | EZ numeric600 is conversion metadata, not a PROS cartridge setter. Blue/cartridge readbacks affect RPM/position conversions; not evidence that a fault is harmless. No gearing/tuning change |
| Voltage output | Arcade mix -> EZ joystick/active-brake path -> existing signed motors/voltage writer | Same input mixing and bounded mV conversion -> heading assist -> single guarded MotorGroup output | Existing math preserved; no added nonzero retries |
| Joysticks | LeftY, rightX; inclusive±5; clamped/truncated1.30 turn; clamp mixed sides;10ms loop | Same base math; mirrored double-negation in EZ resolves to same rightX sign; direct fallback on invalid encoders | 65,025-pair regression passes |
| Active braking/coast | Kp3, target rebasing, UP disables active brake and selects coast | Existing native driver policy retains Kp3, rebase and UP/coast; encoder failure falls back to voltage arcade | No new changes |
| Heading assist | No identical LemLib heading assist | Existing enabled speed-priority heading hold; invalid odometry disables assist for driver period | Preserved; invalid localization already does not globally prohibit manual arcade |
| Fault reads | `src/drive_diagnostics.cpp` reads get_faults/get_flags in observer; no fault-mask driver veto in original application/drive patch | `motor_health::publish/danger` latches valid2/8/unknown; `native_health` also rejects; output writer checks before/between sides | Exact cause consistent with reported ~2357ms revocation. Retained absent proof of erroneous report |
| P14 mechanism fault | Existing lift code has write/read/limit faults, but no new generic motor_get_faults bit2 veto | `matches` + `continuity::mechanism_safe` + per-port latch reject2 for coordinated lift | Drive can remain if mechanism zeros verified; whole lift remains quarantined. No electrical exception introduced |
| Driver authorization | Existing EZ lifecycle-stop then driver-ready; driver loop exits on competition transition | Persistent competition service -> begin_driver -> revoke/drain/zero -> health -> Owner::driver -> neutral rearm;100ms heartbeat | Stops conflicting autonomous writes and stale stick restart. Preserve |
| Driver health monitor | Fault observer is diagnostic-only | Critical health every50ms; transient read zero-hold/fresh/neutral budget; persistent/protective error revokes | Not terminal drop related. Existing zero/bounded recovery retained |
| Output acknowledgement | EZ existing output safety checks | Explicit zero/brake/write ACK, controller validity, A, mode checks, checked bounded locks, between-side ownership recheck | Genuine motor/ownership protection retained |
| Mechanism dependence | Mechanisms serviced alongside drive | Startup/driver mechanisms may quarantine while drive remains if both stops ACK; unknown stop is global | Not the reported cause when initialization drive/odom/mechanisms all1 |
| Sensor dependence | Existing EZ odometry and lift feedback | Manual encoder fallback; failed pose/IMU removes heading assist; autonomous requires localization; lift requires its feedback/limits | No new motor-output dependence on distance/Optical measurements |
| Read-only current-limit query | Not an ownership condition | Capture/entry formerly rejected invalid diagnostic limit read | Removed that veto only; actual current/temp/fault checks and firmware limits unchanged |
| Calibration build | Existing recorder/diagnostics arrangement | Interface9 deliberately blocks powered field-connected driver and autonomous | Keep calibration-only boundary. Use normal Red/Blue Interface8 for competition after repair/qualification; Interface9 is not competition-ready |
| Free recording | Existing EZ recorder has its own lifecycle | Previously required ready AND !faulted AND Owner::driver; calibration menu likewise tied to powered owner | Fixed with observer-only standalone gate. No motor ownership granted |
| Logging | Background bounded ASCII observer | Existing bounded telemetry queue; recorder lower priority; motor sample oneport/20ms; screen single owner | No blocking terminal writes added to commands. Protective observation still intentionally latches a valid dangerous fault |

The original and LemLib tracking offsets are not made equal by this patch. Current LemLib geometry/PID/odometry and V8 are byte-preserved. Existing safeguards for autonomous qualification, exclusive output ownership and native-motion draining are unchanged; their previously documented limitations are not re-investigated here.

## SDK / firmware interpretation evidence

Both installed `include/pros/motors.h` files define faults1=thermal,2=H-bridge driver,4=motor overcurrent,8=bridge overcurrent. Fault6 combines2|4. Flags are a separate API; installed flag bits are1/2/4, while observed64 is undocumented and must remain raw/unknown. Errors=0 makes the sampled result valid under the current API, not a hardware qualification.

Read-only disassembly of **both actual installed** firmware/libpros.a files is saved in `work/urgent-driver-api-ez-4.1.1.txt` and `work/urgent-driver-api-lemlib-4.2.1.txt`. Each validates/locks the device, calls `vexDeviceMotorFaultsGet`, saves its return unchanged, unlocks and returns it. There is no wrapper bit translation explaining2 as a normal flags64 condition. This independently supports the tagged4.2.1 upstream implementation: https://raw.githubusercontent.com/purduesigbots/pros/4.2.1/src/devices/vdml_motors.c . The raw SDK values could still reflect firmware behavior or hardware trouble; no specific Brain/motor firmware version or confirmed SDK defect was supplied. A valid SDK report is not the same as a bench-confirmed damaged component, and this audit does not claim a component diagnosis.

The new behavior relative to EZ is software enforcement, not proof that LemLib physically creates the fault. Different cartridge setup, boot order and firmware state can affect comparison; do not infer cause just from program choice. Existing installed enum definitions and the matching wrappers provide no defensible basis for changing fault2 protection before the competition.

## Passive recorder operation

1. Build Interface9 with Calibration0 below. Keep disconnected from field/competition control. Keep drivetrain supported and lift mechanically secure; use an unloaded safe configuration. Normal initialization still executes its existing zero/home/claw setup; this patch does not make initialization a new actuator-free program.
2. With no motor owner and valid odometry, including disabled standalone operation, the **observer** continues even if a runtime electrical fault prevents driving. Look for `ROUTE START ... access=PASSIVE_NO_OUTPUT` and `PASSIVE CAL: observer only`. No observer call grants Driver ownership or issues actuator commands.
3. Type `:free` then Enter. Tap Space or release then tap R2 to mark; marks remain session/debounce checked. The Brain Free control also works when the PASSIVE CAL page is shown in standalone driver mode. During disabled mode the normal DISABLED page retains priority; terminal commands/Space still work. MOTORS/Back remain read-only. Connecting field control or entering autonomous terminates passive access.
4. Move only the unpowered chassis by hand when mechanically safe, keeping trackers on the surface. Do not force a loaded lift or backdrive a motorized mechanism against restraint. Power-rejected software does not prove mechanical stationarity or load support. Invalid odometry/raw/lift/RPM feedback remains invalid and can reject a capture; it is never fabricated. Powered mechanism availability is no longer mistaken for sensor validity.
5. Powered/passive changes create a new recording session; queued marks from a prior session are rejected. Existing16 measurement/menu modes remain available, but passive observation cannot perform measurements that require powered movement. Repaired/qualified hardware and the normal authorized driver path are needed for those.

## Fastest hardware/firmware isolation sequence

Use existing captured EZ logs rather than repeatedly driving motors reporting H-bridge faults. Record Brain VEXos version and any available motor/device firmware information; save P2/P3/P14 fault/flag/current/temp/device/voltage records with actual program/build identity and **no powered command**. VEX's Devices screen is useful for independent presence/encoder checks: https://kb.vex.com/hc/en-us/articles/14116035521812-Troubleshooting-VEX-V5-Smart-Motors . It does not certify H-bridge health from motion alone.

Stop the program, disable, disconnect battery before each wiring change, label all original connections, support the chassis and mechanically secure the lift. Inspect damaged/bent/loose connectors, pinched cables, heat and damaged motor/Brain ports. Do not test a loaded lift by disconnecting one of its three motors.

For one suspect motor at a time: replace its cable with a known-good cable and compare passive readback. If the report persists, substitute a known-good matching motor at that same configured port with that good cable. Where safe, compare the suspect motor at a known-good configured port with the same good cable. Keep a written identity/port map and restore original assignments. One controlled boot/read per arrangement is enough for evidence; do not repeatedly energize or repeatedly restart to evade a latch. A fault following the cable/motor points toward that component; a fault remaining with the port/Brain points toward the port/Brain/firmware path. Cross-swap conclusions are hypotheses, not repair certification. Persistent unexplained reports across known-good hardware require VEX/PROS support or qualified inspection, not a whitelist. Do not undertake a last-minute firmware/dependency upgrade without a separate backed-up qualification plan.

After repair, deliberately restart once, require valid fault-free readbacks, verify neutral rearm/A/disable and normal stopping in a supported unloaded test, then qualify normal driving. Stop immediately for unexpected turning, heat, current or response. This offline patch cannot certify competition readiness or clear the reported electrical blocker.

## Verification and changed files

`tools/test_urgent_driver.ps1`: passive gate32 combinations; static actual-recorder/menu/dashboard call-site contracts; all existing motor/runtime/adapter/sampler failure injections; actual-runtime driver-entry test with invalid current-limit diagnostic (allowed) versus fault2 (still blocked); rapid queue/free/guided/analysis suites. PASS.

`tools/test_pinnacle_focused.ps1`: offline/navigation, logger1/9, all calibration menu modes,65,025 joystick pairs/65,365 assertions, geometry/shadow/preload400-degree boundary. PASS. These are host mocks/contracts, not a scheduler or physical robot test.

`tools/build_pinnacle.ps1 -Clean -Interface 9 -Calibration 0 -Alliance 0`: actual clean PROS compile/link PASS; `work/urgent-driver-interface9-build.txt`. Saved current binaries and source/binary SHA manifest in `work/urgent-driver-interface9`. Existing competition uint8-to-bool narrowing warnings remain; no compile/link errors. Older all-variant manifests belong to the preserved checkpoint, not this changed source.

Runtime edits: `src/robot_runtime.cpp` (observer gate and diagnostic-only limit read), `src/motion_log.cpp` (PASSIVE CAL Free/menu toolbar), new `include/recorder_access.hpp` (pure observer policy). Tests: updated `tests/continuity_runtime_test.cpp`, new `tests/passive_recorder_test.cpp`, `tests/passive_recorder_contract_test.cjs`, `tools/test_urgent_driver.ps1`. Generated extracted runtime/fixture/provenance and new work evidence updated by tests. Documentation/progress are additional evidence only. `work/urgent-driver-changed-files.csv` identifies exact source/header differences; remaining source/headers/firmware and original reference hashes are verified unchanged.

No robot upload, no new fault masks/exceptions, no tuning, no main merge or remote change.
