# Current-health recovery; permanent motor repair latch removed — 2026-12-04

## Behavior

The custom historical motor repair latch is removed. Per-port control state now reflects the latest **valid control-health** fault read: an active H-bridge/bridge-current/unknown protective fault sets it, and a fresh valid fault-free read clears it. An invalid API read cannot clear it. Raw observer sampling remains informational and cannot grant authority or set/clear control state. Fault history is retained only for diagnostics (`history_mask`, Brain H column); it never gates output. The Brain/terminal no longer report REPAIR LATCH or require a program restart because of history.

Control health always rereads the device rather than refusing the read because of an earlier fault. Active electrical faults still stop drivetrain output; native firmware protection/current limits remain untouched. Mechanism adapter health likewise evaluates current readings rather than a historical motor latch. Actual mechanism references, controller quarantine, stopping checks, home/travel limits and commands remain unchanged; this patch does not automatically re-home or move a quarantined lift.

The existing driver entry/recovery path is reused. When health stops driver entry or interrupts an active driver period, the driver waits at zero in that same period instead of returning permanently. It retries at50ms pacing only when the controller is connected, axes are inside the existing inclusive±5 deadzone, A is clear, and L1/L2/R1/DOWN/B/X are released. R2 remains a calibration marker, not motor authority.

Rearm requires three consecutive current-health passes10ms apart, successful drivetrain zero/brake and mechanism zero acknowledgements, actual driver-mode eligibility and emergency checks. Neutral is rechecked after the health sequence, immediately before restoring ownership. The following driver iteration still starts from reset policy/heading targets and zero; a prior nonzero command is not replayed. Failed stops, unavailable locks, mode changes, controller loss, A, invalid health or a fault returning during the three reads refuse recovery.

Health waiting does not consume the older three-attempt write/heartbeat recovery cap, so more than three reports do not make a resolved motor condition permanent. Waiting issues zero only, not repeated nonzero power pulses. Existing bounded recovery for write failures and all other safety stop reasons are retained. There is no new task, fault controller or generic recovery state machine.

Autonomous still stops/aborts on active faults and is not automatically restarted at an unknown route position. A later healthy manual driver entry can recover without restarting the program. This patch does not resume interrupted autonomous steps, change routes, unlock qualification gates or assert physical clearance.

## What remains unchanged

No drivetrain PID constants, heading-hold gains, speeds, odometry configuration, hardware assignments, autonomous authoring/routes/V8, mechanism motion logic, travel limits, calibration capture logic or serial queue behavior changed. The earlier minimal-runtime/manual fallback and passive recorder remain. Diagnostic field labels and Brain motor-state rendering changed only to distinguish current faults from informational history. Control checks retain existing current/temperature bounds and unknown/invalid-reading handling.

Active fault2 remains H-bridge;6 combines2|4. Nothing in this patch treats flags64 as an electrical fault or relabels a current fault as healthy. **The previously reported physical P2/P3/P14 condition is not established as resolved.** The offline result proves recovery once valid readings actually become healthy, not that those motors are currently fault-free.

## Remaining reasons driver output may be stopped

- An active electrical/thermal/current condition or invalid critical motor health has not passed the three healthy reads.
- Zero/brake or mechanism stopping cannot be confirmed; locks remain unavailable or a required safety service is absent.
- Controller is disconnected/invalid, A is held, or input is not neutral for recovery.
- Actual competition disable/autonomous mode or conflicting motor ownership prohibits driver output.
- Interface9 is connected to field control: it remains a standalone calibration build, not a competition powered program.
- A different non-health safety failure persists, or the existing bounded write-failure recovery is exhausted. This is separate from the removed historical motor repair latch.

A historical H mask alone is never a reason. No program restart is needed solely to clear a resolved motor-health condition. Existing mechanism quarantine/reference problems can still need deliberate operator reinitialization; safely re-homing an uncertain loaded lift is not inferred from a motor fault becoming zero.

## Tests and actual build

Current-source extraction tests execute the real runtime entry, neutral helper, monitor, recovery and driver failure branch. New coverage verifies P2/P3 masks2/6 block while active, resolve during startup waiting without restart, require neutral, retain zero output throughout, and recover in the same driver period after more than three waits. Fault recurrence or stick displacement during healthy validation denies rearm. Failed zero, controller loss, A and autonomous/disabled restrictions remain covered. The policy test confirms a valid healthy read clears active state while history stays; invalid reads and passive samples cannot falsely clear control health. Actual adapter tests confirm current health can become valid after each mechanism port's mask2/6 clears without changing mechanism logic.

Applicable focused regression: `tools/test_minimal_runtime.ps1` (motor/runtime/sampler/adapter, passive gate/menu contracts, rapid recording/queue/analysis, extracted manual-startup fallback), plus `tools/test_pinnacle_focused.ps1` (driver65,025 joystick pairs/65,365 assertions, logger1/9,16-mode calibration menu, plan/navigation and geometry/shadow boundaries). Final results and hashes are in VERIFICATION.json and work/current-health-*.txt. Early host-fixture declaration/timing expectation failures were corrected; earlier transcripts remain as development evidence. No runtime safety condition was relaxed merely to satisfy an obsolete test.

Actual clean PROS Interface9/Calibration0/Alliance0 compiled and linked; log `work/current-health-interface9-build.txt`, saved binaries/source manifest `work/current-health-interface9`. Source/binary hashes are rechecked after testing. Existing narrowing warnings remain; no native compile/link failure. Host mocks do not qualify electrical hardware, task timing, physical stopping or competition readiness.

## Backup and changed files

Pre-edit actual-current project: `backups/current-health-20261204-170937/current-project.zip`,1103 files, including both prior uncommitted urgent/minimal-runtime patches and their evidence. SHA256 `8548340EA28E9527283347B769C71F696811580965FC1F4D648928DD46A24605`. `manifest.csv` contains original SHA/size per file. Large older backup archives and compiler caches remain untouched outside this source/project snapshot. Earlier evidence is not deleted; regenerated test extracts have their prior copies in this backup.

Runtime integration changes are limited to `include/motor_health.hpp`, `include/continuity.hpp`, `include/robot_runtime.hpp`, `src/robot_runtime.cpp`, `src/driver_runtime.cpp`, `src/mechanisms_pros_adapter.cpp`, `src/motor_health.cpp` and `src/motion_log.cpp`. They remove history gating, refresh current-health status, reuse automatic neutral recovery and update diagnostic labels. Focused tests/extraction/progress/report files are additional supporting changes. Exact current hashes and preservation findings are in `work/current-health-changed-files.csv` and VERIFICATION.json.

Original EZ-Template remains strictly read-only. No dependency install, firmware/library change, upload, Git commit or push was performed. The published checkpoint remains untouched; current changes are local.

## Physical check

Use COMMANDS.md to build/deploy deliberately. Keep the robot supported and lift secured. With a fault present, commands must remain zero. Once diagnostics and fresh control health are genuinely fault-free, release all movement/mechanism inputs, verify neutral rearm without restarting the program, then test low-demand manual response, A and competition disable. Do not deliberately create electrical faults or repeatedly power a motor with an active report. Persistent faults still need cable/motor/port/firmware diagnosis as documented in the urgent report. This implementation removes the software-history blocker; it does not certify hardware repair.
