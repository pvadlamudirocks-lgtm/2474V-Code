# Slots 1/2 — mode-only correction, 2026-12-12

**Both programs compiled and passed targeted software tests. No upload was performed.**

Confirmed original source for both: `C:\Users\vadla\Downloads\2474V-Competition-Final`. All 791 files match the frozen Competition-Final recovery copy. The original and frozen copies remain unchanged. Match-Profiles was not used as correction source.

## Independent programs

| Directory | Alliance flag | Slot | Upload name | Budget |
|---|---:|---:|---|---:|
| RED | 1 | 1 | 2474V RED MATCH | 15,000 ms |
| BLUE | 2 | 2 | 2474V BLUE MATCH | 15,000 ms |

Both retain Interface 2, Calibration 0, TrackingGeometry 1 and PoweredMenu 0, exactly as the user-confirmed upload logs. No alliance mirroring, route replacement or movement optimization was introduced.

## Backup and preservation

The complete original project, including all existing local compiled files, was backed up before modifications in `backups/2474V-Competition-Final-pre-modefix.zip`, with a per-file SHA-256 manifest. All 791 archive entries were verified. Its last local build record identifies RED. No Brain flash read was performed: a byte-identical original onboard BLUE binary has not been independently backed up/verified. The complete original shared source, frozen dependencies and confirmed Alliance 2 build flags remain available for rollback rebuilding. This is not represented as a verified flash image of both installed programs.

All original route, settings, alliance-configuration source, driver, PID, odometry, lift/mechanism and library files are byte-identical in both isolated copies. The original selected stage-3 route is retained, not exchanged for Slot 8's preload-only fallback. A route that previously ran longer than 15 seconds can now be cut short by the required deadline; no path or speed was changed to conceal that.

## Mode/timing changes only

- `src/main.cpp`: reuse validated Slot 8 persistent dispatch, enabled-driver fallback and observed-period latch. A scoped match session wraps the ORIGINAL selected-route call, including preparation. No switch/Y selection or custom autonomous trigger was added. Driver reentry does not repeat initialization/calibration.
- New `src/competition_session.cpp` and `include/competition_session.hpp`: live mode authorization, first software-observed autonomous timestamp, wrap-safe deadline and once-per-enabled-period handling.
- `src/robot_runtime.cpp`: the active session supplies selected-route authority instead of the old connected+competition-switch+non-field overlap requirement. NativePort and Routine use the same 15-second origin/limit. Final owner grant rechecks actual authorization. Lift-controller initialization/heartbeat timestamps remain current and separate from that absolute clock, preventing an artificial update-gap failure.
- `src/telemetry_queue.cpp`: capture MODE STATUS and SLOTS12 session records through the existing nonblocking queue.
- New-copy project metadata defaults to RED Slot 1 or BLUE Slot 2. Parent build/upload helpers verify each source/binary set and reject other slots or swapped colours.

No original authored routine body or call parameters were edited. Original `runPractice(...,60000,...)` source remains intact; its actual execution is bounded by the match context. Legacy authored budget banners may still print 60000: `SLOTS12 SESSION ... limit=15000` and the session guards are authoritative.

Normal controller Run enters enabled standalone Driver Control after initialization. Built-in Controller Timed Run, competition-switch and official-field autonomous require genuine enabled-autonomous status; no physical switch is a prerequisite. Genuine disable, mode loss, A stop, required feedback, native motor protection, mechanical limits, heartbeat, exclusive ownership and cancellation/drain remain enforced. Nonzero autonomous output is rejected at 14,650 ms, retaining the existing 350 ms cancellation reserve inside the 15-second budget. Autonomous cannot restart during that same enabled period. Driver resumes when genuinely authorized after safe drain, without restart.

The software clock is the earliest observed enabled-autonomous state, not an unavailable external hardware-edge timestamp. Actual stop/drain latency and powered mode transitions require physical verification. A raw 5→0 trace still contains no autonomous bit and cannot authorize autonomous; USB/controller channel interference is not bypassed by this fix.

## Verification

PASS native PROS 4.2.1 clean compilation/linking for both colours with the original build flags. Logs: `evidence/native-RED.txt`, `native-BLUE.txt`. Packages, hot ELF and full source/build manifests are under `artifacts/RED` and `artifacts/BLUE`; independently compilable projects are `RED` and `BLUE`.

PASS original source/route/tuning/mechanism preservation for both. PASS 125 session checks, actual-main dispatch tests (standalone driver, genuine autonomous without CONNECTED, field/switch, duplicate callbacks, missed driver callback, disable and driver reentry), deadline expiration, and startup preparation charged to the same 15-second clock. Actual motor-writer/drain fixtures cover A, disable, stale/revoked output, health faults and write failure. Tests use mocked hardware, not powered qualification.

PASS correct RED1/BLUE2 dry runs, rejection of wrong colour/slot pairs and Slots 3/8, source/binary provenance, and final 791-file original/frozen preservation. No dependency changes, upload, GitHub push, or writes to Driver Skills, Programming Skills or experimental Slot 8 were performed.

## Upload and first physical tests

Use `UPLOAD_COMMANDS.ps1` only when ready. It explicitly targets RED Slot 1 and BLUE Slot 2 with their original names and `--after none`, so it does not automatically start either program. Never use an unguarded default-slot upload from the internal template or original source.

Connect PC USB directly to the Brain, not the controller. After upload, confirm each name/slot and alliance. Test ordinary Run with neutral controls after READY. Then disconnect PC for the first Controller Timed Run test, align at the ORIGINAL start and keep people clear. Press/release A to start and retain A stop access. Confirm original movement, cancellation by the 15-second budget and authorized driver handoff. With a competition switch held in AUTON beyond 15 seconds, outputs must remain stopped and must not repeat; a genuine driver/disabled boundary rearms the next autonomous period. Field disable always wins. Native readiness/protection may still block output and must not be masked.

For rollback, copy the preserved original source into another isolated directory and rebuild with the original Alliance 1/2 flags. Do not compile inside or modify frozen backups. Existing pre-fix local binaries are in the backup ZIP; do not assume a stale binary is the intended alliance.
