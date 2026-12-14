# Rapid calibration and Brain dashboard verification — December 3, 2026

## Scope and preservation

Active project: C:/Users/vadla/Downloads/2474V-LemLib-2E. Initial cwd was the Codex document workspace; all project work used an explicit project working directory. The original EZ-Template reference was not modified or used as a Git worktree. No dependency install, robot upload, PID/odometry tuning, motor remapping or qualification enabling was performed.

Pre-edit source backup: backups/rapid-dashboard-20261203-172457/source.zip with manifest.csv and git-status.txt. All 828 manifest entries were checked for length and SHA-256 against ZIP contents (including zero-length files). ZIP SHA-256: 7BC617BA11F91A715591863509C3636D753DF9F14C73995BFE60498B75E8AC27. This retains the user's newer continuous recorder, not only checkpoint e042282969a7b6606201c83f34c71656db6230fc. Other historical backups remain untouched.

Protected source comparison is recorded in work/rapid-preservation-comparison.json and work/rapid-preservation.txt. The new infrastructure extends the user's CONTINUOUS_CAL_RECORDER_V1 path. Existing V8, driver and autonomous logic changes in main/autons/auton_commands/driver_runtime/optical_toggle are limited to routing their existing print calls into the bounded sink. Robot runtime changes add read-only observation/menu dispatch and startup telemetry; motor ownership, health masks, watchdog and actuation logic are retained.

## Implemented behavior

- Interface9 starts free recording automatically. R2/Space creates numbered captures; guided mode advances only accepted measurements through 25 named steps. Existing 16 modes remain runtime selectable. Calibration commands never actuate mechanisms and cannot authorize autonomous.
- Capture includes local pose, timestamp, lift P16, commanded claw (physical state explicitly unknown), P5/P7/P16 raw readings, IMU, four motor RPM, API error indicators and drive stationarity. Raw details join by session + waypoint ID + timestamp, not a repeated periodic ID alone. R2 detail is acquired in that recorder pass; real scheduling/USB latency remains unmeasured.
- Guided geometry capture requires valid odometry/lift/raw/RPM and existing stationary RPM checks plus 200ms stable pose. Timing event markers permit motion; they describe human observations, not sensor-confirmed completion. Retry, undo, reset and review are isolated to standalone calibration. Brain footer and bounded terminal parser share session-checked dispatch; no normal driver button mappings were added.
- Compact recording targets 100ms. Detail defaults to 1000ms in include/rapid_calibration.hpp, with explicit raw mode available. Optional missing sensor messages are suppressed except requested captures/raw diagnostics. Device availability still appears on the dashboard.
- The serial producer uses fixed 1024-byte records and a 64-record ring with take(0), no flush and no terminal write. Contention/full/oversized messages are counted and dropped; no retry in control. Writer sends outside all application mutexes at low priority; partial failures produce a resynchronization fence. LOG_STATS and Brain counters expose drops/truncation/write errors.
- A single screen task owns all active screen calls. It copies a bounded snapshot with take(0), renders outside the mutex every 200ms and retains the frame between redraws. Dashboard shows team/mode, pose, P16, commanded claw, software health, device mask, fault/recovery, rejection, instruction and latest accepted result.
- Map defaults to an explicitly unverified local odometry view. It projects canonical clockwise headings, measured asymmetric chassis outline, 96-point trajectory and amber authored plan. Surveyed boundary/landmarks require a supplied valid transform and explicit verification. No field coordinate or landmark was invented. Claw/lift swept envelope is marked unqualified. Invalid/extreme projection values are rejected before integer conversion.
- Offline Node analysis preserves input bytes, SHA-256 provenance, CSVs, named/lift observations, relative pairs, human timings, missing/invalid evidence and review candidates. It rejects corruption, conflicts, undone captures and missing raw detail/session boundary for recommendations. Human report contains tables. It never edits or authorizes robot configuration.

## Blocking, scheduling and memory audit

PROS defaults from installed headers: priority8, stack8192 bytes. Recorder priority7; keyboard6; serial writer6; display6; motion observer7; existing safety/competition services retain default priority. Queue capacity is 64KiB plus metadata; workflow holds 25 guided and 64 history captures; dashboard retains 96 trail poses and 8 optional landmarks. All are fixed capacity. Display/queue tasks use default stacks; on-device stack high-water marks and scheduling overhead have not been measured.

Logger/menu synchronization is take(0), and no active application logger flush remains. Existing output/mechanism/transition safety locks using TIMEOUT_MAX were deliberately preserved; they are outside the new logger mutex and require the later continuity audit. Terminal write may still block the isolated writer task itself, but it holds no producer/control lock. Standard formatting has bounded destination sizes. Rendering can stall its own background task without controlling motors. The legacy blocking terminal read is likewise isolated in the keyboard task.

The SDK/LemLib may still emit their own messages; this change does not rewrite third-party logging. No original malformed raw serial stream was supplied, so the precise prior decoding-error root cause cannot be established offline. High message volume, interleaved writers, partial writes and host decoding are possible contributors, not proven findings. ASCII sanitation/framing, serialized own output, reduced cadence and missing-data analysis address those failure modes without claiming measured throughput.

## Verification evidence

Before changes: work/rapid-baseline.txt and work/rapid-optical-baseline.txt contain passing focused and Optical suites. After changes: rapid-final-tests, rapid-analysis-final, rapid-focused-final, rapid-full-regression, rapid-optical-final, rapid-diagnostics-final and rapid-phase6-final transcripts. Full Pinnacle matrix includes driver exhaustive 65,025 joystick pairs / 65,365 assertions, lift/mechanisms, three diagnostics configurations, strict Phase6E.1, interlock, authoring and four isolated native candidate suites. Focused tests include 138 offline checks, 32 navigation checks, logger modes1/9, all16 menu modes, new menu/mailbox commands and geometry/shadow constraints.

New tests exercise queue overflow/wrap/size, actual producer with absent writer and mutex contention, guided/free progression/reject/debounce/undo/reset/history, canonical map/field transform/invalid projection, and analyzer corruption/duplicates/conflicts/missing sensors/retries/heading and millis wrap/provenance/immutable raw input. Host RTOS stubs do not prove actual scheduler/terminal concurrency; those are explicit physical acceptance items.

Native clean variant results, source hashes and binary hashes are retained under work/alliance-artifacts and work/rapid-final-variants.txt. Installed real PROS headers/libraries were used, not the host mocks. Detailed final status is appended below when collection finishes. Initial compile defects in SDK Pose construction/aggregate assignment were fixed before the successful builds; earlier failed build transcripts remain evidence.

Known warning categories: pre-existing PROS uint8_t-to-bool narrowing in runtime authorization checks; existing native guard/motion indentation warnings; host Pinnacle executor unhandled navigate warning; legacy test indentation warnings; optional host Zig libunwind redeclaration warnings. No claim of warning-free compilation is made. The legacy executor's navigate case remains separate from the tested native navigation executor; no tuning change was made to silence warnings.

## Remaining physical requirements and rollback

Robot/lift repair, mechanical zero and signs, all scoring heights/gaps, safe current retreat/turn/loader/extraction envelope, commanded-versus-observed claw state and loaded timings must be retested. P2/P3 persistent fault2 remains a genuine blocker for strict native qualification. No fault mask was altered. Distance geometry remains unqualified, application disabled; Optical automation and competition/fallback routes remain locked. No invented human-clearance signal was introduced.

On hardware verify disconnected/stalled terminal continuity, capture/rejection feedback, Brain readability/touch latency, log drops and sensor validity, actual odometry/heading against independent physical survey. RAM capture history is bounded and nonpersistent. Timing results include human and scheduling error. See RAPID_CALIBRATION_OPERATOR_HANDOFF.md for exact build/upload-by-operator/record/analysis instructions and physical worksheet.

Rollback without destroying new evidence: stop/disable, keep this package, extract the original source.zip into a separate sibling review directory, verify manifest hashes, then selectively restore original source only after checking current changes. Do not extract over the active project blindly; original backup paths may use Windows separators. No original EZ-Template or Git checkpoint needs modification. Rebuild the deliberately selected variant after any restore. No upload was performed here.

## Modified-file inventory

New headers: dashboard_view.hpp, rapid_calibration.hpp, telemetry_queue.hpp. New sources: rapid_calibration.cpp, telemetry_queue.cpp. Extended headers: motion_log.hpp, pinnacle_logger.hpp, pinnacle_menu.hpp. Runtime/display/logger/menu: robot_runtime.cpp, motion_log.cpp, pinnacle_logger.cpp, pinnacle_menu.cpp. Logging-call-only edits: main.cpp, driver_runtime.cpp, autons.cpp, auton_commands.cpp, optical_toggle.cpp.

New tests: rapid_calibration_test.cpp, telemetry_producer_test.cpp, rapid_mock/pros/rtos.hpp, telemetry_host_stub.cpp, calibration_analysis_test.cjs. Extended calibration menu test. Updated host test wrappers link telemetry stub/rapid implementation. New tools: test_rapid_calibration.ps1, calibration_analysis.cjs, analyze_calibration.ps1, verify_rapid_backup.ps1, verify_rapid_preservation.cjs, package_rapid_calibration.ps1. Docs: this report, operator handoff, progress record. Package manifest gives exhaustive source/evidence coverage and hashes.

Package exclusions: Git metadata/authentication state, toolchain/cache directories, generated object/test executable files and recursive unrelated historical backups. Required firmware/libraries, complete src/include, tests/tools/docs, selected prior test sources, new build variants/evidence and original pre-edit source backup are included. Earlier backups remain in the active project; they were not deleted or overwritten. No new commit or push is required by this calibration task; existing checkpoints remain untouched.
## Collected exceptions and diagnosis

The standalone Zig diagnostics wrapper could not build its compiler_rt/libc++ cache (`Unexpected` writing builtin.zig); no robot code was changed to work around that host toolchain failure. Equivalent driver/diagnostics/lift/mechanism/interlock suites passed in the GCC full matrix. GCC was used for additional recovery fixtures.

The old work/diagnostics/live_recovery_test.cpp asserts that LiveRecovery arms. Actual include/pitch_recovery.hpp has `active_enabled=false` and returns pass-through before arming. Its SHA-256 is identical to e042: 6bc12fb1a8ff9cf4b180de14ec9163eca8ff637e2a66957657551f1e0b305f7f. The old assertion is an obsolete expectation of a deliberately retired feature, not a regression introduced here. The original fixture is preserved unchanged; a new retirement regression verifies pass-through/no ownership. Do not re-enable recovery to satisfy it. See rapid-legacy-live-result.txt and rapid-recovery-current.txt. This diagnostic distinction supplements, rather than hides, the failed attempt.

The first preservation verifier mistakenly requested nonexistent src/driver_heading_hold.cpp. It was corrected to include/driver_heading_hold.hpp and reused the completed 655-file hash comparison only after rechecking every current hash. Final evidence is rapid-preservation-final.txt; initial error transcript is retained.

Additional verification files: tests/recovery_retirement_test.cpp and tools/test_recovery_current.ps1. The original source ZIP intentionally excludes IDE/cache state; current .vscode project settings are included separately in the delivered project package. They were not changed.

Final calibration clean build linked: hot text48.27KB, data3.64KB, bss46.07MB (SDK split-package section report); Red37.24KB and Blue37.24KB hot text. These linker sizes are evidence, not measured free heap/stack headroom. Source capture contains the 64KiB ring and bounded display/workflow storage. Detailed timing, stack high-water and screen/serial performance still require hardware.

## Reproduction commands

Run from the active project in PowerShell with the existing host GCC under work/diagnostics/host-gcc/w64devkit/bin. Toolchains/caches are deliberately not redistributed in this source package; do not mistake host test stubs for native SDK validation.

```powershell
.\tools\test_rapid_calibration.ps1
.\tools\test_pinnacle_focused.ps1
.\tools\test_pinnacle.ps1
.\tools\test_optical_toggle.ps1
.\tools\test_phase6e1.ps1
.\tools\test_recovery_current.ps1
node .\tools\verify_rapid_preservation.cjs --cached
.\tools\verify_rapid_backup.ps1
.\tools\build_alliance_variants.ps1
.\tools\verify_rapid_variants.ps1
```

The full hash comparison can be regenerated without `--cached`; the cached mode still checks every current hash against the completed comparison. ZIP/package verification scripts require PowerShell7/.NET modern APIs. Build and analysis operator commands are in the handoff. No compilation command uploads to hardware.

Lost trailing free-mode records cannot always be inferred without an independent final count; absent/failed LOG_STATS is not proof of zero loss. Guided missing steps, ID gaps, source framing and error counters are evidence checks, not a transport-integrity guarantee.

## Final collected result

All four clean native variants compiled and linked successfully; build process exit0. Red Interface8/alliance1, Blue Interface8/alliance2, calibration Interface9/alliance0 and fallback Interface2/alliance0 are preserved in work/alliance-artifacts. Final fallback hot text48.34KB/data3.64KB/bss46.07MB; calibration hot text48.27KB. Current bin contains fallback; explicitly rebuild calibration before an operator upload. Variant verification checks each saved binary SHA-256 and every src/include hash against the current source. All four manifests match.

Passing final evidence: 16/16 full Pinnacle suites; focused suite including all16 runtime modes and session-isolated Brain command mailbox; Optical Red/Blue/default and sole-writer/autonomous-veto/API tests; new rapid producer/workflow/projection/analysis suites; Phase6E.1, 150 native-guard scenarios/56,007 bounded pairs, exhaustive65,025 driver inputs/65,365 assertions and interlock; current recovery retirement and bench fixtures. The auxiliary Zig cache failure and obsolete legacy live fixture are explicitly retained/diagnosed above, not counted as passing tests.

The pre-edit backup, frozen-reference comparison and saved native variant hashes passed verification. No robot upload or physical qualification occurred. All feasible requested offline implementation is complete. Packaging includes the final source, original backup, complete required libraries, scripts, reports, operator worksheet and selected old/new test evidence. The final archive has a per-file SHA-256 manifest and independent archive verification JSON alongside it.
