# B2B6R2 / continuous preload reconciliation — 2026-12-12

The previously concurrent B2B6R/B2B6R2 changes are now explicitly preserved as the requested development implementation. No movement algorithm, coordinate, lift target, PID, odometry setting or motor protection was changed during reconciliation. The installed B2B6R2 wall-exit change was already present and was retained rather than reapplied or replaced.

| Guarded build profile | Competition profile | Preload variant | Implementation | Maximum budget |
|---|---:|---:|---|---:|
| match | 0 | 0 | Original segmented stage-7 preload release/retreat | 15,000 ms |
| development | 1 | 0 | B2B6R2 aggressive linear preload plus Stack 1 | 60,000 ms, non-field only |
| curve | 0 | 1 | Continuous preload candidate, strict score and original retreat | **15,000 ms**, non-field only |

The curve profile deliberately uses the match session clock; it is not the 60-second development session with a different name. Every profile still stops on genuine mode loss/disable, A stop, ownership loss, required-feedback/motor protection and deadline. Controller Timed Run ending its autonomous period overrides the development maximum; no profile forces autonomous to continue into Driver Control. Nonzero output cutoff for match/curve stays 14,650 ms to retain the existing 350 ms cancellation reserve.

## B2B6R2 wall-exit evidence and scope

User-reported B2B6R observation: routine stopped at 1.170 s; wall movement took 650 ms and ended at (0.057,5.593,1.15 degrees), 1.094 inches from (0,4.5,0). This exceeds the original 1-inch strict waypoint check but fits the existing noncontact 1.5-inch / 8-degree transit envelope.

Only the aggressive development route's wall-exit gate changed from verifyPose(exitStart) to the already installed verifyTransit(exitStart,false). No corrective movement is enabled by that false argument. Match fallback retains its original strict wall-exit gate. Curve retains its separate continuous straight-wall crossing gate. Actual preload/Stack 1 scoring and pickup still use strict verifyPose and the existing claw/lift/stationarity checks. Existing transit gates elsewhere in the aggressive route were preserved; this is not a global tolerance widening.

The new regression feeds the reported physical endpoint into the actual extracted transit implementation and confirms acceptance. Route-level assertions independently prove strict wall exit in match fallback, transit wall exit in development, strict pickup/preload/Stack 1 scoring, and the continuous route selecting only preload+retreat with a 15,000 ms session. No physical test is claimed merely from this host replay.

## Work performed

- Preserved installed B2B6R2 source and local binaries in local recovery tag `slot8-b2b6r2-before-reconcile-20261212`, commit `b42790e58882cefa07cbd34595577dd6d89c90c0`.
- Retained the previously tested continuous implementation and both independent alternatives. Existing route dispatch/build helper already maps the three requested selections correctly; no unnecessary runtime rewrite was introduced.
- Updated the source equivalence fixture to compare the unchanged routeStage scoring/Stack 1 body separately from the newly authorized fastLinearOneStack function. Fixed a CRLF indexing error in that fixture; production logic was not altered to satisfy a stale expectation.
- Added targeted assertions for route selection, the measured wall miss, retained strict contact checks and the curve profile's genuine 15-second budget.
- Re-ran relevant Batch 1, Batch 2A and continuous-candidate suites. Native builds for development, match and curve are collected under `work/reconcile-b2b6r2`; curve is built last for the immediate physical test. Final outcomes and hashes are in FINAL_RESULTS.md there.
- Historical concurrency warnings in the earlier Batch 2B report describe the previous checkpoint. This reconciliation resolves that source-selection conflict for the verified current build. A later source edit/rebuild can still invalidate provenance and must not be ignored.

## Immediate physical test

Use Slot 8 only. Do not run a fresh build/edit from another window while using the prepared binary. The final record must say profile=curve, profile_id=0, preload_variant=1, deadline_ms=15000, Interface 2, Calibration 0, Alliance 1, TrackingGeometry 1 and PoweredMenu 0.

Connect PC USB directly to the Brain for upload, with controller USB disconnected. Confirm the current Brain programming/system COM port; do not reuse COM3 blindly. The guarded helper explicitly targets Slot 8 and uses `--after none`; it does not automatically start the program. Exact copy/paste upload and direct-Brain USER-port terminal commands are supplied in the final response. No upload was performed by Codex.

Before powered motion inspect the full robot/load swept area for the provisional curve. Use the measured (0,0,0) start, correct lift reference and clear travel path. First rehearse unloaded if curve clearance has not been established. Run `2474V EXP CURVE` from Slot 8 using built-in Controller Timed Run; press/release A to start the countdown, keeping A available to stop. No custom trigger or competition-switch prerequisite is added.

For activation, the already successful USB-disconnected procedure remains preferred. Live logging can be tested using PC-to-Brain USER USB only, never a controller wireless terminal during the test. If direct-Brain live logging has not yet passed the A/B comparison, do not claim it reliable. A raw5->0 trace with no autonomous bit is still a missing mode-delivery event, not a reason to bypass authorization.

Capture SIMPLE FAST WALL HANDOFF, FINAL HANDOFF, REACHED, 100 ms samples, first failure, clearance hold, strict release and retreat completion. Check actual wheel-speed continuity, loaded lift clearance, final pose and whole-session timing. A commanded continuous join and a host-model result do not establish actual physical continuity or a five-second score/retreat time. Stop on corridor/clearance loss. Verify Driver Control returns after genuine enable, without reinitialization.

## Selection and rollback

`tools/build_slot8.ps1 -Profile match` prepares the segmented fallback. `-Profile development` prepares B2B6R2. `-Profile curve` prepares the continuous candidate. All deployment remains explicitly Slot 8. The older B2B4 native trial and source checkpoints remain preserved; none was installed over the current program.

No upload, GitHub push or changes to frozen competition, Driver Skills or Slots 1–7 were performed. The continuous candidate and aggressive development route remain physically unqualified beyond the user's supplied results; scoring/retreat within approximately five seconds and complete one-stack scoring within 15 seconds are still physical goals.
