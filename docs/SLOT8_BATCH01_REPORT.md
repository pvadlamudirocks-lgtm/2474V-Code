# Slot 8 Batch 0/1 — Timed Run activation and handoff

Date: 2026-12-12. Experimental project only. No robot upload, GitHub push, Batch 2 work, or physical qualification performed.

## Result and scope

The configured match program accepts **genuine enabled autonomous**, including Controller Timed Run when the controller supplies that state, without requiring CONNECTED or the SDK's competition-switch classification. Normal Run remains Driver Control. Official field autonomous is supported by the same match session authorization; physical behavior remains unverified.

Default selection: Interface 2, Calibration 0, Alliance 1 (existing Red selection), TrackingGeometry 1, PoweredMenu 0, CompetitionProfile 0, upload Slot 8. Match runs the preserved **stage-7 preload release and retreat**, not stage 1. The complete existing one-stack route remains a separate CompetitionProfile 1 development candidate; it is not enabled by default. Stack 2 remains geometry-locked.

No route coordinates, speeds, PID gains, odometry constants, lift targets, scoring tolerances, driver mappings, or mechanism algorithms were tuned. Existing modified firmware/LemLib.a is retained byte-for-byte.

## Batch 0 preservation

The full frozen Competition-Final was copied before edits; all 791 files matched SHA-256. The full baseline, including original compiled packages and metadata, is in `checkpoints/baseline/original-791-files.zip`, with `frozen-manifest.csv` beside it.

Local baseline commit: `fd875d11eb90dbcf155cf3eb7ce8ff7c1702c100`; tag `slot8-frozen-20261212`; branch `slot8-frozen-baseline`. Implementation uses separate branch `slot8-batch01-20261212`. No remote was configured or pushed. Final implementation commit/tag and changed-file inventory are recorded in `work/batch01/checkpoint.txt` and `changed-files.txt`.

Only experimental project.pros changed its default slot from 3 to 8. Helpers reject the wrong absolute project path, root reparse points, other upload slots, changed modified-LemLib archive, and source/binary provenance mismatches. Upload requires an explicit `-Deploy`; otherwise it only prints a dry run. Slots 1–7 have not been accessed for deployment.

## Exact PROS status findings

Installed kernel: PROS 4.2.1; installed LemLib headers 0.5.6 with the project's modified archive. Installed `include/pros/misc.h` defines DISABLED=1, AUTONOMOUS=2, CONNECTED=4, SYSTEM=8.

Exact upstream 4.2.1 sources, tag commit `09b5020e32239923afb6164bfae363d413750db6`:

- [controller.c](https://github.com/purduesigbots/pros/blob/4.2.1/src/devices/controller.c): competition_get_status returns vexCompetitionStatus; is_autonomous tests bit 2. Field is CONNECTED+SYSTEM; switch is CONNECTED without SYSTEM. **SDK switch classification does not establish that a physical switch is attached.**
- [controller.cpp](https://github.com/purduesigbots/pros/blob/4.2.1/src/devices/controller.cpp): C++ wrappers forward these APIs.
- [system_daemon.c](https://github.com/purduesigbots/pros/blob/4.2.1/src/system/system_daemon.c): following initialization, status transitions select disabled, autonomous, or opcontrol using DISABLED/AUTONOMOUS. CONNECTED is not an autonomous callback prerequisite. Kernel mode changes can delete the prior callback task.

Read-only copies are preserved in `work/batch01/reference/`. Actual Timed Run flags have not been measured here. Examples raw 2, 6, and 14 all permit enabled match autonomous. Raw 0 is driver; raw 5 is disabled+connected. The previous 0→5→0 trace has **no autonomous bit** and cannot authorize autonomous. This implementation never invents one. A new MODE STATUS record captures observed raw transitions, timestamps, decoded bits, owner and session state through the existing nonblocking telemetry queue.

## Changes and execution chain

1. `include/competition_session.hpp`, `src/competition_session.cpp`: small explicit mode/deadline context, raw status decoder, first observed autonomous timestamp, once-per-enabled-period latch, match/development profiles. No motor or sensor writes.
2. `src/main.cpp`: retain existing persistent competition service; callbacks publish requests. Live genuine-mode fallback handles missed callbacks. Repeated callbacks do not repeat the routine; an observed disabled/driver boundary rearms it. Enabled Driver Control is dispatched after cleanup without reinitialization/calibration. Normal Run never starts autonomous.
3. `include/t62_school_route.hpp`: parameterize checkpoint selection without changing route body. Stage 7 is explicit preload fallback; stage 3 is preserved one-stack candidate. Stage 1 remains pre-release and is never used as scoring fallback.
4. `src/robot_runtime.cpp`, `include/simple_auton.hpp`: explicit session wraps existing runPractice/NativePort. Active session authorizes configured match on Timed Run or official field. The legacy non-field overlap path no longer requires a physical-switch flag. NativePort, Routine and final writer guards share the session timestamp. Final owner grant rechecks mode, emergency and stop/fault state. Existing revocation, zero output, cancellation and synchronous drain remain before session destruction. Unrelated unloaded custom-line field output remains denied.
5. `src/telemetry_queue.cpp`: capture MODE STATUS records. No serial write was added to a motor path.
6. `project.pros`, `tools/build_pinnacle.ps1`: slot 8 metadata and explicit profile build flag/signature.
7. New `tools/slot8_common.ps1`, `build_slot8.ps1`, `upload_slot8.ps1`: guarded clean build and explicit Slot 8 deployment. Both profile artifacts retain source and package hashes.
8. New `tests/slot8_*`, mocks, `tools/prepare_slot8_tests.cjs`, `test_slot8.ps1`, `test_slot8_deployment.ps1`, `verify_slot8_preservation.ps1`: focused actual-source fixtures, provenance and preservation checks. `.gitignore` excludes generated caches/evidence directories from routine staging; evidence is packaged separately.

The school fast/practice lift construction is intentionally retained. Changing the old NativePort field argument would also change lift behavior and activate unrelated qualification gates; the new session supplies competition authorization independently. Existing lift limits, soft home, stationary release requirements and clearance tolerances are unchanged. No claim is made that this proves their physical suitability on official fields.

## Timing and transition guarantees versus limitations

Match absolute budget is 15,000 ms from the **first software-observed** genuine enabled-autonomous state, not route-body entry. Automatic Toggle startup, entry checks, lift and route operations consume that same budget. New nonzero autonomous output is rejected at 14,650 ms, reserving 350 ms for the existing zero/cancel/drain path. Development is separately selected, 60,000 ms with the same reserve, and rejected on official field control.

Genuine disable, loss of autonomous mode, A stop, required feedback failure, active motor protection, ownership loss, heartbeat expiry and existing operation precision/timeouts can still stop a routine. These are not bypassed. Driver output cannot overlap stale autonomous ownership; the service returns to driver after cancellation/drain, not after restarting initialization. Physical handoff latency and the 350 ms cancellation allowance still require V5 measurement; this is not a measured hard-real-time guarantee.

If initialization has not completed when the controller starts a period, execution cannot precede it. Always wait for ready before Timed Run. No external controller edge timestamp is available; the budget origin is the earliest observed software state. Do not claim it measures an unseen earlier hardware transition.

Existing legacy comments referring to switch-only practice and the preserved route's `budget_ms` banner can describe older settings. For this configured program, `SLOT8 SESSION profile=... limit=15000` and the explicit session guards are authoritative. Legacy powered diagnostic menus are not selected (PoweredMenu 0); this change does not unlock them or unrelated Pinnacle autonomous.

## Verification evidence

`work/batch01/focused-regression-timed-run.txt`: PASS actual-source extraction and baseline equivalence for protected motion/lift/release functions and the route body; 125 session checks; actual native writer/drain fixture; actual main dispatch and actual school route fixtures for profiles 0 and 1. Covers raw enabled-autonomous without CONNECTED, official field, duplicate callbacks, disable boundaries, normal Run, 0→5→0 not starting autonomous, deadline boundaries/wraparound, nested session rejection, A stop, stale driver writes, motor-health/write failure and revoked drain.

These are host tests with mocked hardware and scheduling; they do not establish real motor response, controller flags, RTOS race freedom or physical timing. `work/batch01/native-timedrun-development.txt` and `native-timedrun-match.txt` are the final native clean PROS build logs. Earlier native-final/native-* logs describe superseded switch-policy builds and must not be treated as the current build evidence.

`deployment-regression.txt` records invalid-slot, wrong-root and stale-provenance rejection with no serial call. `preservation.json` verifies all 791 frozen and original live competition files, all Driver Skills files, all baseline ZIP entries, protected experimental files, and both final artifact source/package hashes. `artifacts/match/build.json` and `artifacts/development/build.json` contain exact binary hashes/configuration; `current-build.json` identifies the active match build. See `FINAL_RESULTS.md` for collected results.

## Audit findings and remaining restrictions

Batch 1 addresses F01–F11 where they concern live mode entry, field/Timed Run authorization, session clock origin, ownership grant, duplicate execution, startup budget and driver handoff. No speed or precision relaxation was introduced to make an incomplete route appear successful. Required sensor validation, readiness, controller/A status, motor protection, mutex acquisition, stop-pending state, heartbeat, stationary checks, lift tolerances, route precision and per-operation timeouts can still reject output. Their existing detailed reason logs remain intact.

The main unresolved activation blocker is a controller/VEXos session that never reports genuine enabled autonomous, as in the historical 0→5→0 trace. The new program must report that rather than start a custom autonomous. A physical Timed Run test is necessary. Official field execution is software-tested, not field-tested. The full one-stack route is not qualified to finish within 15 seconds. Stack 2, chaining, center return, PID/odometry changes, broad tolerance changes and driver-triggered autonomous are out of scope.

## Commands and rollback

See `SLOT8_PHYSICAL_TEST.md` for exact build, dry-run and separately approved Slot 8 deployment commands. Nothing was uploaded automatically.

The frozen 791-file ZIP is a complete original restoration source; extract only into a separate inspection folder if needed. It contains original slot-3 metadata and must **not** be uploaded directly. Preserve current work before switching Git checkpoints. The tested implementation tag is `slot8-batch01-tested-20261212`. The original Competition-Final, frozen projects, Driver Skills and preserved Slot 1 scoring autonomous are rollback resources and were not modified. Do not use a blanket restore or copy over those originals.
