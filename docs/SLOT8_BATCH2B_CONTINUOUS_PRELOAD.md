# Batch 2B — continuous forward-first preload candidate

2026-12-12. Experimental Slot 8 only. No upload or physical qualification performed by Codex. Default match build remains the verified segmented preload; the new path requires an explicit `curve` build.

## Final integration blocker: concurrent changes

All three native builds and the focused regressions/preservation checks completed successfully. AFTER validation, another writer added `B2B6R FAST LINEAR ONE STACK` and changed oneStackCandidate in the active route header; bin packages were removed/replaced. These changes were not made, overwritten or adopted as validated behavior here. **The latest working tree is not certified for deployment.**

All completed artifacts/manifests are preserved in `work/batch2b/artifacts`. An exact 669-file production-source snapshot in `work/batch2b/verified-source` was SHA-256 matched against those completed manifests. The tested route header was reconstructed from the recovery checkpoint plus this implementation without replacing the live external edit, which is separately captured in `concurrent-route-observed.hpp`. The local source checkpoint records the tested header while leaving newer working changes unstaged. Root bin files are not the new validated artifact set; use the dedicated artifacts. Stop concurrent writers/builds, reconcile the B2B6R change, then rerun verification before deployment. No repeated rebuild was launched to chase external changes.

An ideal differential-drive check using configured diameter, 450 wheel RPM and track width captures the path in 1880 ms at (-14.1189,15.8786,267.5479 degrees). It assumes instantaneous wheel response/lift readiness and no slip/load/latency: this is a theoretical feasibility check, **not** physical timing or a five-second scoring result. Its source/result are preserved in work/batch2b.

## Recovery checkpoint

The current local B2B4 route, optional five-inch recovery implementation, binary packages and build metadata were preserved BEFORE changes. Recovery tag: `slot8-pre-batch2b-continuous-20261212`; commit `90a2fd1777d9e4683ffc06dfb87c03bb1f3e4fe7`. Full source/header/firmware/binary/tool/test/document recovery ZIP and manifest are in the timestamped directory named by `work/batch2b/recovery-location.txt`. All 802 archived files were SHA-256 verified (`recovery-verification.txt`). Earlier Batch 1/2A tags and frozen projects are retained. Work is on local branch `slot8-batch2b-continuous-20261212`; no GitHub push.

## Physical evidence supplied by the user

| Trial | Parameters | Observed result |
|---|---|---|
| B2B2 | lead .35, maxSpeed 65 | 2.61 s curved transit, endpoint (-6.115,12.295,271.69 degrees) |
| B2B3 | Similar curve | Nearly identical endpoint; roughly 3 s added by five-inch recovery |
| B2B4 | lead .60, maxSpeed 65, minSpeed 20, earlyExitRange .35 | Native return at 1.08 s, (-1.333,12.959,328.88 degrees); about 6.91 in and 57.38 degrees from staging |

These are user-reported physical measurements. They are not measurements of this new candidate. The B2B2 duration is consistent with the 2600 ms native timeout plus wrapper scheduling; absent the original internal exit trace, timeout is a likely explanation rather than a proven internal exit reason. A short native return does not establish arrival.

## Linked native implementation investigation

The active firmware/LemLib.a remains exactly SHA-256 `02B95C0657A22A699E776817674ED9BB8F90728D4E4EF91115BE893AC7C72043`. It is a modified archive, not assumed byte-identical to the stock 0.5.6 template. The native symbol is `_ZN6lemlib7Chassis10moveToPoseEfffiNS_16MoveToPoseParamsEb`. Current application propagation in NativePort::motion forwards forwards, horizontalDrift, lead, maxSpeed, minSpeed and earlyExitRange directly with designated initialization; no dropped minSpeed or lead parameter was found. The installed declaration and successful actual native compile validate that interface.

[Tagged moveToPose source](https://github.com/LemLib/LemLib/blob/v0.5.6/src/lemlib/chassis/motions/moveToPose.cpp) provides the reference algorithm. Its relevant behavior:

- Robot convention is inches, +Y forward, clockwise degrees. Native converts heading to standard mathematical angle and flips by pi for reverse.
- Before close range, carrot = target minus final heading unit vector times `lead * distance_to_target`. It is a moving carrot, not a fixed waypoint or a request to travel sufficiently forward first. With .60 and the wall-exit start, this carrot can initially lie to the right of the starting X even though the final goal is left.
- At distance below **7.5 inches**, native marks close and snaps the carrot to the target. It then computes robot/carrot side-of-target predicates using earlyExitRange as a plane offset.
- **When sameSide changes from true to false, close is true, and minSpeed is nonzero, native exits before requiring full position/heading settling.** earlyExitRange=.35 is not a promise of a .35-inch final radial error. Disabling this branch with minSpeed=0 still does not prove arrival: timeout and PID/cancellation exits remain.
- The ordinary loop also depends on timeout, close state, lateral and angular exit conditions, and motionRunning. During close, lateral error is a projection; before close its sign follows the carrot direction. PIDs are reset at motion start; no tuning was changed here.
- Stock code ends with zero motor commands. Async submission or a nonzero minimum speed does not remove that terminal zero. The application's unchanged Routine::move additionally enforces stationary handoff. Queuing such calls is not proof of continuous chaining.

Actual archive disassembly (not only stock source) is retained as `work/batch2b/pose-disassembly-relocs.txt` and full archive disassembly. It confirms:

- Offset 0x39a loads float 7.5 (`0x40f00000`); 0x39e compares target distance, and 0x3aa onward branches on close state.
- 0x514–0x52a tests side change, prior side, close state and the minSpeed stack field, then branches to the exit path when minSpeed is nonzero.
- PID update and ExitCondition relocation calls, carrot geometry and motor output calls remain present. The archive also has additional close-range output-cap logic; stock cap behavior must not be attributed wholesale to this modified binary.

The B2B4 endpoint is inside 7.5 inches. The reference side predicates switch at that observed pose despite the large residual; a focused reference-model test reproduces that condition. This strongly explains B2B4 without implying that ARM code was executed on the host or recovering the complete original source of the modified archive. No library patch/replacement was made.

[Native pursuit implementation](https://github.com/LemLib/LemLib/blob/v0.5.6/src/lemlib/chassis/motions/pursuit.cpp) can follow one path through multiple points, but separate ordinary native motions still stop at their ends. This candidate reuses the project's already installed bounded RollingApproach controller instead of introducing a new queued worker or depending on the problematic Boomerang early exit.

## Implemented candidate

`FastPreloadPath` in `include/fast_preload_path.hpp` derives from the existing RollingApproach geometry/controller. It constructs one centerline through the original anchors:

1. Straight from (0,0,0) to the original wall exit (0,4.5,0). It commands straight motion until observed Y reaches 4.5, with the existing 1-inch/4-degree departure bounds. It does not turn early to cut the wall distance.
2. A forward-first cubic quarter-ellipse-style curve from wall exit to staging (-7.671,15.701,271.5). The standard cubic tangent factor .5522847498 and the measured anchor differences derive the control handles. They are provisional trajectory controls, not new measured scoring coordinates. Centerline points progress forward and left between the existing endpoints.
3. The existing final-line samples/controller from staging to scoring (-13.747,15.801,271.5). Staging is a rolling handoff, not a native task boundary or stationary wait.

`Routine::fastPreload` uses the existing guarded practiceLineOutput and the same exclusive autonomous owner, 10 ms service, hardware feedback, emergency and deadline checks. It launches no native movement task, so no native worker can race this custom writer. No library or global PID change is involved. The existing rolling gain/slew values and **45/127 per-side bound** are retained; this solution does not simply increase the old maximum speed.

The method starts the existing 119.79-degree lift target only AFTER the observed wall gate, overlapping lift raising with the curved transit. Final line entry requires the existing settled clearance gate, shared acceptance floor and absolute error <=4 degrees. Missing clearance permits one existing bounded stop/hold (500 ms in match, 1000 ms in development) before rechecking the actual corridor. This is a necessary clearance stop, not a hidden three-second recovery. Clearance loss after final-line entry stops/fails. It never blindly proceeds to scoring.

The final approach preserves the existing capture corridor, then stops and requires actual stationarity and the existing final alignment. The route performs its original verifyPose, lowers to 38.41, verifies settled scoring height, opens at the unchanged anchor, delays the existing 120 ms, and retreats to the unchanged measured retreat. No five-inch recovery, extra turn or native move is added by the candidate. The existing segmented and native diagnostic paths remain separately available.

The proposed **wall-exit time** improvement comes from removing terminal braking, native PID dwell and stationary verification at the non-contact join, not shortening the measured 4.5-inch distance. A smaller physical distance is not justified by supplied body/obstacle-clearance measurements and was not invented.

## Build selections and competition protections

New `VALKYRIE_PRELOAD_VARIANT`: 0=segmented fallback (default), 1=continuous candidate, 2=archived B2B4 native trial (source diagnostic only; no new reviewed deployment profile). The original stage-3 B2B4 branch is retained under variant 2; its source and compiled recovery checkpoint are preserved.

Guarded `build_slot8.ps1 -Profile match` selects profile 0 / variant 0, 15 s, preload-only fallback. `-Profile curve` selects profile 0 / variant 1, **15 s**, preload-only test. `-Profile development` retains profile 1 / variant 0, 60 s non-field one-stack route. All use Interface 2 / Calibration 0 / Alliance 1 / TrackingGeometry 1 / PoweredMenu 0. The new variant is included in clean-build signatures, provenance and upload-name validation (`2474V EXP CURVE`).

The candidate custom writer remains **non-field only and physically unqualified**; it rejects official field execution rather than unlocking an unqualified path. The default match fallback retains official-field support. Genuine competition-switch autonomous and Controller Timed Run autonomous are accepted through the unchanged session policy; no custom trigger exists. USB/controller terminal interference is not fixed or bypassed by this work. The 15,000 ms match budget and 14,650 ms nonzero-output cutoff remain unchanged, including startup time. Driver, mode callbacks, native motor protections, P5 policy, cancellation/drain and scoring safeguards are preserved.

## Validation and remaining qualification

Host tests exercise the actual new path and extracted actual fast runner, with mocked I/O and prescribed pose samples: nonzero wall/line joins, exact anchors, forward-first geometry, B2B2/B2B4 endpoints not accepted as arrival, missing/lost lift clearance, strict terminal capture, field rejection, invalid service, rejected writes and deadline. Route tests verify explicit curve selection, unchanged release/retreat and absence of redundant native turns. Existing Batch 1 and Batch 2A suites are rerun; historical fixtures were adapted only for the already present optional recovery argument and new explicit variant, not by weakening scoring assertions.

Prescribed path samples demonstrate control-flow behavior, **not** drivetrain tracking, speed, collision clearance or a five-second result. New swept-path clearance and loaded stability must be checked physically. No calibrated physical speed, delay or new field anchor was invented. The ordinary one-stack route's post-preload source is byte-equivalent to the pre-change local snapshot. Segmented fallback operations are compared with the successful Batch 2A sequence. Actual motion/release routines, driver, PID/odometry, session authorization and modified archive are protected by equivalence checks.

See `work/batch2b/FINAL_RESULTS.md` for collected native build results, regression outcomes, package hashes and final checkpoint. The completed match artifact is segmented; subsequent concurrent changes mean the active bin directory is not certified. The separately preserved curve artifact is not automatically promoted. `SLOT8_BATCH2B_PHYSICAL_TEST.md` gives the review-first test sequence.

## Target and stopping criteria

Approximately five seconds for preload score+retreat is a **physical optimization target, not an achieved result**. Candidate navigation has a bounded 3500 ms timeout; automatic Toggle startup, home settling, descent/release and retreat still consume time. Measure whole-session time and overlapping operation durations; never add nested durations twice. If this path misses, loses corridor/clearance, requires the bounded clearance hold or fails to improve complete score+retreat time, preserve the first failure trace and use the segmented fallback. Do not widen scoring tolerances or silently add a large recovery. Preload+Stack 1 within 15 seconds remains a later physically measured goal, not enabled by this change.

## Rollback

No production/frozen project or Slot 1–7 deployment is involved. Recovery sources/binaries: local tag `slot8-pre-batch2b-continuous-20261212` and verified 802-file ZIP. Preserve subsequent work before checking out that tag. Generated current-build evidence may not match a restored tag; rebuild with the guarded helper before any separately authorized deployment. For the simpler route without restoring old source, select `-Profile match` in the current codebase. No upload was performed.
