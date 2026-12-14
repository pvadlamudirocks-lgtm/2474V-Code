# 2474V Override — software readiness, December 7, 2026

This document supersedes the earlier development-prep and authoring status notes. The package is based on the verified GitHub commit `340f517b703b3b05cb5d977d69c57219b1386e5a`, which descends from Codex geometry commit `b85a10321113e520e701be8c8a005c98f7e0aed5`. The earlier checkpoint remains unchanged. This is an isolated development candidate; no robot upload or physical qualification has occurred.

## What is ready

- Geometry source of truth remains `include/robot_geometry.hpp`. Default tracking offsets remain +1.200/+2.000; +0.475/+1.000 are experimental only. Lift height conversions retain their existing powered limits. The reference C is geometric, not proven physical odometry origin.
- Separate locked route slots for Auto 1, Auto 2 and Skills in `include/override_routes.hpp`. `config::override_route` defaults to legacy. No invented field coordinates. No enabled new route. Existing production school preload, driver and PID tuning are unchanged.
- Field collection after preload is separate from Match Loader collection. Existing stationarity, clamp pose, lift, measured claw dwell and extraction-clearance requirements remain. Actual Match Loader pickup still requires its separate clearance handoff.
- Skills mode: explicitly selected and independently approved. Up to 60 seconds, at most 64 stages and 16 score profiles, constrained by the actual stage list. Each additional cycle has a measured budget and margin; the cycle begins immediately after a completed score or is skipped entirely. Existing match mode is limited to 15 seconds. Actual field-control status does not distinguish match versus Skills, so correct route selection is an operator requirement. The separate Skills native-review and field qualification flags remain false.
- Existing point, heading, Boomerang, reverse, compatible chaining, measured-region lift overlap and height commands retained. Motion profiles default unset; no arbitrary speeds. Swing is available in the powered diagnostic menu; an independent route-level swing with a measured swept path is not newly enabled.
- Stage timing and endpoint logs (`PINNACLE STAGE index=...` and `PINNACLE ENDPOINT index=...`) report the executor's completion and cached valid feedback, not a guarantee of actual movement or scoring. No extra sensor reads at stage exit.

## One-build powered diagnostic menu

Dedicated non-field build only:

```powershell
powershell -ExecutionPolicy Bypass -File tools/build_pinnacle.ps1 -Clean -Interface 2 -Calibration 0 -Alliance 0 -TrackingGeometry 0 -PoweredMenu 1
```

Do not upload until the native build has passed and the physical test environment is prepared. It rejects field-control autonomous movement. The menu requires actual enabled autonomous status with a non-field competition switch. Selection alone does not move hardware. Before an enabled test, position the unloaded robot at the known physical start, lift lowered, clear test area; disable before approaching or measuring. A/disable and the existing motor, localization and output-owner protections remain in effect. No emulated autonomous or automatic next test. If the status/callback is still wrong, use the no-output ModeProbe, not a bypass.

With the diagnostic program running and terminal connected, outside enabled autonomous, type `:test=menu` then Enter. Select a test with `:test=forward24` (example) then Enter; select only when the area and placement are appropriate. Selection is one-shot and expires after about five minutes. `:test=cancel` clears it. `D` requests replay outside a partially typed command. The dashboard displays the pending test name. Confirm the selection in terminal, then initiate a genuine supervised Timed Run. If terminal input is not delivered by the local CLI, do not guess which selection is armed.

Available: stationary, forward24, forward48, short6, reverse24, cw90, ccw90, turn180, turn15, wrap, diagonal, boomerang, reverse_boomerang, swing, chain, return_origin, offset_cw, offset_ccw, lift_timing, overlap, segment. Existing bounded test bodies and speeds are reused. `segment` is disabled until `robot::test_menu::segment_trial` is configured with a qualified reference, physical start and reviewed unloaded clear path. Do not skip prerequisites to test a loaded scoring or mechanism segment; use a qualified full prefix or a separately reviewed setup. The dedicated diagnostic build is NOT for competition. Restore PoweredMenu=0 before competition.

## Measurements and JerryIO

Use the existing Google Doc `Vex measurements`. The JSON templates are an intermediate software input; there is no need to measure everything again or fill JSON during first period. `docs/override-field-template.json`, `docs/override-field-template-auto2.json`, and `docs/override-field-template-skills.json` retain unset actual coordinates. Official nominal values are references, never silently substituted for actual measurements.

```powershell
node tools/override_planner.cjs self-test
node tools/override_planner.cjs plan survey-auto1.json new-auto1-draft
node tools/override_planner.cjs import edited.path.jerryio edited-controls.json survey-auto1.json
```

The draft includes editable JerryIO metadata, SVG preview, reviewed coordinate JSON and commented LemLib movement suggestions. Its geometric-C targets and straight interpolations are not an actual LemLib follow asset or certified collision-free path. Import preserves linear and cubic control points and headings. Editor version 0.11.0 metadata was reviewed against upstream source; the actual website import still needs a smoke test. Use `docs/override-synthetic-preview.path.jerryio` only for that test. It is deliberately synthetic, not a route to upload. Set VEX GPS coordinates, inches and the Override built-in field. Verify editor field alignment; the drawing perimeter and measured inner-wall frame are not interchangeable.

Target kinds: `red_dot` (surveyed R pose), `center` (explicit geometric C pose), `collection_pin` (lowered collection only, lift_deg=0), `held_pin` (requires actual elevated pin offset from R), `goal_gap` (requires goal socket center x/y, robot heading h, `gap_measured:true`, `socket_x_from_R`, and measured `front_edge_to_socket_in` or both `base_gap_in` and `base_edge_to_socket_in`). For square-on goal approach the latter is the distance along robot forward from base face to socket center; not the corner radius. If both direct and summed distances are entered, supply `consistency_tolerance_in`; disagreement is rejected. Lateral socket X relative to R may be derived from actual held-pin X and measured signed lateral error. Do not assume elevated claw reach. All pose targets use inches and clockwise headings from +Y. Label each waypoint source as measured or planned. Reverse is an explicit boolean; heading always refers to the robot front.

Optional `envelope_r` is a measured bounding rectangle in robot-local coordinates relative to R (`minX,maxX,minY,maxY`, `envelope_measured:true`). Without it the tool marks mechanisms/load as unscreened. Even with it, the sampled chassis and endpoint envelopes are not actual swept-volume certification; check physically, especially raised mechanisms and corners. No automatic collision avoidance or motion authority.

## P8 and physical endpoint review

`docs/override-distance-survey-template.json` contains suggested ruler ranges and empty actual readings. Record five raw readings in mm (including invalid values), actual ruler distance, wall height, square alignment and observed visibility. P8's existing measured mounting is read from geometry header; P9 absent and P10 pending. Optional reset candidates additionally need actual field dimensions, R pose, wall identification and beam visibility.

```powershell
node tools/override_planner.cjs ranges distance-survey.json distance-review.json
node tools/override_endpoint_review.cjs parse terminal-log.txt parsed-log.json
node tools/override_endpoint_review.cjs template endpoint-survey.json
node tools/override_endpoint_review.cjs review endpoint-survey.json terminal-log.txt endpoint-review.json
```

The range review reports median, spread, invalid readings, bias and a shadow axis estimate where appropriate. Partial ruler-only data is accepted even if field dimensions or reset rows remain incomplete. Automatic correction is still disabled. One left range sensor cannot independently establish X/Y/heading.

The endpoint review uses separate physical R start/end coordinates and headings in one fixed frame. Choose the exact zero-based terminal motion record index, and explicit runtime reference offset from R. Default `geometric_C_candidate` is not qualified. It distinguishes physical-minus-target, odometry-minus-target, and odometry-minus-physical, and reports repeatability. For heading-only targets it omits target XY error; for point-only targets it omits target heading error. Invalid/missing terminal samples are rejected, not replaced by older valid samples. Optional manual records are available for tests with different terminal formats. Keep raw terminal captures and independent ruler evidence; route-recorder data is diagnostic only.

## Verification and remaining work

Linux host GCC C++20 with strict warnings: 189 offline checks passed for each tracking selection 0 and 1; 32 navigation checks; 55 powered-menu checks. Node CLI: 39 planner checks and 16 endpoint checks passed. Actual synthetic plan generation, metadata re-import, SVG parse and incomplete input rejection exercised. Host C++ syntax checks of native adapters passed for Interface2/default, Interface2/powered menu with each tracking selection, Interface8, and Interface9/experimental tracking. Incompatible menu/Interface9 rejected at compile time. Relevant starting source blobs were checked against GitHub; surrounding PROS headers came from the provided source snapshot. The actual ARM PROS compiler/linker, Windows PowerShell and JerryIO browser are not available here, so their verification is not claimed. The local installer runs focused checks and optionally actual clean native builds. No code is uploaded by these scripts.

Before field work: verify the genuine competition callback/enable state with the existing screen-only ModeProbe if still unresolved, run local native build verification, import the synthetic JerryIO test, and conduct only the remaining necessary supervised powered localization tests. Previous raw sensor/passive tests and geometry evidence are retained. Keep current tracking offsets as the initial comparison. No new field coordinates until the actual field survey. Do not automatically enable offsets, wall corrections, loaded routes, expanded lift travel or competition qualification from the software tests.
