# Pinnacle offline verification — finalized December 2, 2026

## Scope and result

Implemented the four offline phases as additive calibration, geometry, bounded autonomous infrastructure and verification. The current deployment remains locked/unconfigured. Physical calibration, competition authorization and scoring success are not claimed. See `PINNACLE_CALIBRATION_AND_HANDOFF.md` for exact operating, build, sensor-wiring, calibration, route-authoring and rollback instructions.

The pre-edit reference ZIP matched all 628 corresponding local files. A timestamped 788-file source/config backup was created and hash-verified before edits. Existing user changes were preserved. No upload, dependency installation, Git commit/push, PID adjustment, odometry change or EZ-Template reference operation occurred.

## Requirement-to-evidence audit

| Requirement | Implementation / evidence | Status |
| --- | --- | --- |
| Reuse current baseline and candidates | Hash comparison CSV; original backup manifest; candidate stationarity predicate copied unchanged; all candidate suites run against original files | Complete offline |
| Independent opt-in calibration; preserve driver | Compile-time mode defaults off; recorder-only hook; driver source hashes unchanged | Complete offline |
| R2/Space coalescing, debounce, session, cancel/retry | Existing event OR, `Capture`, session-tagged keyboard events; `c`/`r`; logger tests and pure capture tests | Complete offline; terminal/human timing physical |
| Raw telemetry, invalid flags, separate command/observation | `pinnacle_logger.cpp`, actual logger tests with stubbed APIs; raw errors and range acquisition timestamps | Complete offline |
| Stationary paired measurements and moving events | Relative projection, heading/lateral gate, positive backoff; logger modes 1/9 tests | Complete offline |
| Named preload/stack/retreat/loader/lift/timing trials | Mode/event tables and explicit six-position lift sequence; mode selection and instructions | Implemented, physical values unset |
| Known-distance independent sensor logging | P8/P9/P10 centralized configuration, selected sensor validity, device/type and separate errno reads | Implemented, mounting calibration pending |
| Correct range-to-wall geometry | Four wall normals, rotated offsets, heading-180 left beam, coordinate preservation tests | Complete offline |
| Checkpoint validity/fallback | Calibration/visibility/lift/speed/stability/freshness/incidence/discrepancy checks; native stationary-only checkpoint | Implemented, no surveyed wall enabled |
| Bounded optional/required docking | Time/travel/speed, stable feedback, stop/drain, required abort, no odometry-only success for required docking | Complete offline; target qualification pending |
| Single owner and mechanism writer | Adapter composes existing NativePort; no new motor task; persistent service unchanged; protected-section and file hash audit | Preserved; hardware scheduling not physically tested |
| Progress lift start / clearance loss | Surveyed straight transit, trigger distance, continuous corridor/heading/lift checks; success and loss tests | Complete offline |
| Actual stationarity after native return | Original candidate native feedback predicate; temporal settling; motor RPM and command checks | Complete offline; provisional thresholds require physical validation |
| Separate elevated / collection release | New strict `pinnacleOpen`; phase validation, XY/heading/lift/stationarity gate; old home-release paths unchanged | Complete offline |
| Preload → loader → stack → same goal infrastructure | Typed stages, profiles, return/retreat/extraction limits, explicit collection/close/handoff order, shared deadline | Infrastructure complete; field route intentionally unconfigured |
| Human loader clearance | Opt-in fresh R2 release/press, stationary hold, bounded timeout; no delay fallback | Implemented but procedure qualification disabled |
| Optional second cycle | Boundary after two scores, measured duration + margin, no partial start; admission and skip tests | Complete offline, disabled |
| No Toggle / no invented route defaults | New Action enum has no Toggle; empty plan/NaN physical values/false gates | Verified |
| PROS build and API/link compatibility | Real clean PROS builds of locked selector/calibration and preserved default; V5 binaries generated | Complete offline |
| Baseline regressions distinguished | Four exact failures reproduced against untouched backup; preserved file hashes | Verified; legacy failures remain |
| V8/driver/tuning/continuity preservation | All 788 original file hashes checked, only two explicitly modified source files; protected route/runtime sections checked | Verified |
| Source package, backup, instructions and progress | Cohesive source/evidence ZIP, separate original backup ZIP, manifests, this report, detailed handoff and progress file | Delivered with final artifacts |

## Tests

| Suite | Result |
| --- | --- |
| Pinnacle pure geometry/capture/executor | **144 checks passed**; synthetic fixtures only |
| Passive logger stationary pair (mode 1) | Passed: invalid stationary capture, accepted positive gap, rejected forward “gap”, cancel/retry, session IDs and ranges |
| Passive logger moving timing (mode 9) | Passed: 100 ms moving interval captured without stationary requirement |
| Existing driver | Passed: 65,025 joystick pairs / 65,365 assertions |
| Existing Phase 6E.1 | Passed |
| Existing interlock | Passed |
| Original candidate overlap | Passed |
| Original candidate final approach | Passed |
| Original candidate native stationarity | Passed |
| Original candidate integrated executor | Passed; four candidate suites total 78 PASS cases |
| Existing lift | Failed at `lift_control_test.cpp:8`, expectation of -180 RPM; identical backup failure |
| Existing mechanisms | Failed at `mechanisms_test.cpp:14`, expectation including -180 RPM; identical backup failure |
| Existing command route | Failed at `auton_commands_test.cpp:75`, old timeout/stage expectations; identical backup failure |
| Existing diagnostics frozen heading-hold comparison | Failed at `drive_diagnostics_test.cpp:23`; identical backup failure |

The existing `test_auton_commands.ps1` additionally has stale source-extraction and historical-hash assumptions: it extracts through newer unrelated route functions, then expects a November 28 baseline/default. The new runner extracts just the current command function and reports its genuine pre-existing expectation failure. No working driver, lift, mechanism or route behavior was changed to make these tests green. The complete wrapper deliberately returns a failure status for these four failures.

Final raw evidence is under `work/pinnacle*`: `pinnacle-tests-final.txt` (full matrix), `pinnacle-pure-final.txt` (last expanded 144-check run), `pinnacle-baseline-comparison.txt`, `pinnacle-preservation-final.txt`, `pinnacle-build-selector8-final.txt`, `pinnacle-build-default-final.txt`, `pinnacle-export-comparison.csv`, plus `work/pinnacle/test-summary.txt`, `baseline-summary.txt` and logger captures. The pure test count in the earlier full matrix is 142; two subsequent phase-sequencing checks brought the final dedicated run to 144. No unrelated repeated test runs are implied.

The native compiler exposed and corrected the actual PROS 4.2.1 namespace (`pros::c::E_DEVICE_DISTANCE`) and required error-header inclusion. The first sandbox build failed before compilation due to MSYS kernel-object access; reviewed native execution completed actual compilation, cold/hot linking and binary generation. PROS CLI 3.5.6, kernel 4.2.1, LemLib 0.5.6 were retained. No mock compile is presented as a PROS build.

## Preservation and differences

Only **two original files** changed in this task: `src/autons.cpp` and `src/robot_runtime.cpp`. All other 786 original files are byte-identical to the backup. New files are listed in the handoff and package manifest. The separate Git diff from HEAD also contains substantial pre-existing user work and is not an accurate measure of this task; `*-from-backup.diff` records only this integration relative to the actual pre-edit files.

Protected checks cover the old route implementations, V8 runner, native health policy and standalone overlap diagnostic. Driver code, `src/main.cpp`, `src/chassis.cpp`, mechanism code/configuration, PID/odometry settings, Makefile, project dependency metadata and firmware libraries are unchanged. LemLib library SHA-256:

`02B95C0657A22A699E776817674ED9BB8F90728D4E4EF91115BE893AC7C72043`

No command or write targeted `C:\Users\vadla\Downloads\2474V Startup Recovery`. No existing V8 backup was overwritten. Original project preservation here is based on the actions taken, not a newly invented before/after hash audit of that reference project.

## Package contents and exclusions

The source/evidence ZIP includes complete current src/include/firmware, Makefile/common.mk/project.pros, static assets, existing documentation/tests/tools/vendor/archive material, relevant root source backups, the pre-edit backup with its manifest/Git evidence, original candidate sources, regression transcripts, comparison diffs and package manifest. It also includes the two historical Phase 6E.1 implementation files needed by that host suite. Candidate tests can fall back to the included evidence/native_candidate directory.

Excluded: `.git` history/state, generated `bin`/`.d` artifacts, compiler installations, CLI state/authentication settings, temporary caches and unrelated recursive historical backup archives. No dependencies or active source were intentionally excluded. To run host tests elsewhere, provide an existing compatible GCC with `-Compiler`; no host compiler binary is bundled. The original source/config backup is also supplied separately. ZIP members and coverage are SHA-256 verified, and the package manifest excludes only its own recursive self-hash. Packaging does not commit or publish anything.

## Physical blockers

The new route cannot run until calibration and frame values are supplied and independently qualified. P2/P3 fault 2 remains a strict blocker for new native execution; all existing motor protections remain. Field width, sensor optical origins/yaws/height profiles, goal gap, loaded lift targets, clearance distances, loader pose and procedure, actual settling/timing and the coordinate reference are physically unresolved. The provisional start and nominal field dimensions are documented, not silently installed as competition targets.

No full JerryIO route was invented. Range samples and human observations are sequential and imperfect; tests do not prove sensor accuracy, hardware concurrency, loader clearance, mechanical release, wheel traction or scoring. Moving wall correction remains native-disabled. Only one calibrated lift height per sensor profile is supported at a time; other heights are rejected. The new native adapter remains supervised Timed Run only. The optional second cycle remains disabled. These are explicit qualification limits, not claims that the robot is match-ready.

December 3 second-pass/Optical update: current installed patches were preserved and rerun. See OPTICAL_VERIFICATION_2026-12-03.md for current 138/32 focused counts, full matrix, unchanged baseline failures and driver-only Optical ownership evidence. Old first-pass counts do not describe the current patch set.

Latest geometry/preload audit supersedes prior legacy-failure status: GEOMETRY_SHADOW_PRELOAD_REPORT_2026-12-03.md documents why all four failures were obsolete expectations. After test-only repairs all suites pass, including current/legacy/bypass heading diagnostics. Driver gains, speeds, tracking offsets and authored routes were not changed. Shadow/fallback/envelope tests and all 16 menu selections pass. New artifact/native-build evidence is retained separately from older Optical/first-pass snapshots.
