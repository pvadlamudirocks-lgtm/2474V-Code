# Measured geometry, shadow localization and preload fallback

## Preservation and changes

Development branch: geometry-shadow-preload-2026-12-03, based on Optical commit ac0ea251d6f907d8f0b4aaa54b32e0cd23ab70ce. The user's measured pinnacle_config.hpp and ROBOT_GEOMETRY_2026-12-03.md were copied to backups/geometry-shadow-2026-12-03 with hashes, then committed as f0fa0cc before implementation. No previous checkpoint was reset or overwritten.

Measured entries remain P8 (-4.50,+5.00), yaw 270°, height 10.50 inches; P10 (+4.00,+2.75), yaw 90°, height 11.00 inches; P9 absent. Coordinates are sensor optical origins in inches relative to the odometry reference, +X right/+Y forward, clockwise yaw from +Y. At robot heading 0, P8 points global -X and P10 +X; at heading 180 they reverse. Range input is millimeters, converted once using 25.4 mm/inch. Robot heading is converted to radians for trigonometry. Tests use the actual entered geometry and synthetic walls only in test fixtures.

The measured footprint is internally consistent: -7.00 to +6.50 gives 13.50-inch width; +8.75 to -6.75 gives 15.50-inch length. The asymmetric footprint does not imply an origin shift. Claw forward extent 11.75 agrees with 8.75+3.00, but applies only to the measured lift configuration, whose P16 value must still be recorded. The sensor origins are 2.5 inches inboard of each side edge; verify that beams clear all structure at their measured heights. Neither height nor footprint is used to silently change tracking offsets, track width or PID.

## Shadow localization

`shadowCorrection()` returns a pure proposal and never changes a pose in place, odometry, qualifications or motor output. It uses a temporary geometry copy for measured-but-performance-unqualified mounts. The normal correction function still rejects unqualified geometry. Real application has an additional master gate `apply_distance_corrections=false`.

For passive driver observation, opt in with `shadow_localization_enabled=true` and configure only a physically surveyed known flat-wall entry in `shadow_walls`. No wall coordinate, incidence/confidence threshold, discrepancy bound or range window is invented. Unconfigured walls produce explicit rejection logs. The existing recorder samples three ranges at 50ms spacing, orders the circular history chronologically and prints at most every 250ms. It logs original/proposed x,y,heading, acceptance/rejection reason, sensor qualification and `applied=0`. Four-motor RPM determines eligibility for a stationary proposal; movement/invalid feedback rejects it. The records are sequential observations, not atomic physical stationarity certification.

At an explicit native stationary wall checkpoint, the default disabled-application path logs the same kind of shadow proposal and returns without setting odometry. Missing, stale, obstructed, inconsistent, unconfigured or otherwise rejected optional range data skips correction instead of failing the route. Required-feedback docking retains its deliberate safe-abort behavior. P9 absence cannot fault normal driver/lift operation. No arbitrary boot correction is added.

To collect: confirm sensor wiring and optical origin, survey the actual wall plane in the same odometry frame, establish its usable surface at 10.5/11-inch beam heights, physically establish unobstructed view, then enter measured filtering limits and range bounds. Enable shadow logging only, build once with Interface 9, use standalone driver mode, and save DISTANCE SHADOW lines during stationary observations at heading 0/90/180/270. Compare proposed coordinates against independent physical measurements. Keep `.calibrated=false` and `apply_distance_corrections=false` throughout this process. A plausible proposal is not permission to apply it. Range-only shadow does not estimate heading or both coordinates from one wall.

## Independently qualified preload fallback

The existing preload-only plan validator is extended to reject wall checkpoints and sensor docking, loader handoff, collection phases, optional cycles and commands after the first score. A valid one-score plan does not require stack profiles, loader extraction/retreat dimensions or distance qualification. It still requires an independently surveyed frame, finite preload profile, proper close/score dwell budgets, stage limits, strict pose/heading/lift/stationarity release and all existing health/ownership/watchdog/deadline checks.

Separate configuration fields are `select_preload_fallback=false`, `preload_review_approved=false`, `preload_competition_qualified=false`, and empty `preload_plan`. They are independent of full Match Loader qualification. The native adapter, release gate and field-mode gate consult the selected route's review/competition flag. This fixes the otherwise hidden dependency on the full route's review flag. Enter a readable static Stage array using the existing pinnacle_authoring helpers and point preload_plan at it; leave all qualification gates false until physical acceptance. No route coordinates or lift heights are supplied in this task.

This prepares competition fallback infrastructure, not a physically qualified competition routine. Current field authorization still expects an actual authorized competition mode and the configured event operation policy. Since Achieve no longer guarantees field control, event start/stop/mode handling must be reviewed and qualified with the event's setup before deployment. The software does not invent a new controller trigger or spoof competition state. A manual competition switch is an officially accepted option, but its diagnostic authorization must not be mistaken for a qualified competition program.

## Official loader and controller rules review

Review date December 3, 2026, official v3.0 manual and Q&A. Alliance rule 5.2.3 allows team loading during both timed periods; 3.3.4 requires release before robot contact. Rules 4.1.1, 5.3.1 and 5.3.9 limit controller interaction during autonomous to starting/stopping the routine. Therefore a mid-routine R2 loader-clear confirmation is not competition authorization. It remains disabled and diagnostic-only. Loader movement itself must not be confused with robot-control permission. No delay or made-up sensor signal is enabled.

Sources: [official manual](https://games.recf.org/achieve/3.0), [Q&A 137: start/end controller presses only](https://games.recf.org/achieve/qa/137), [Q&A 131: manual competition switch and stopping](https://games.recf.org/achieve/qa/131), [Q&A 101: loader position](https://games.recf.org/achieve/qa/101), [Q&A 104: unsafe reaching through raised loader](https://games.recf.org/achieve/qa/104). Q&A 101 permits an up loader after match start; Q&A 104 forbids reaching through it into active field space. A legal, reliable clearance sensing/procedure still needs explicit review and physical qualification; field_clearance_signal remains null and both clearance qualifications remain false.

## Lift envelope

Dedicated V8LiftService already rejects feedback above 400°, while the general mechanism configuration retains a historical 401.7° clearance reference. Accepting a target above the feedback ceiling was inconsistent: it could be accepted then fail during service. Target requests now reject nonfinite, negative or >400° values immediately. Nothing clamps 401.7 to an invented replacement. Tests verify rejection at 401.7, acceptance at the existing 400 boundary, and zero-output rejection of feedback 401. The general driver's existing range/speeds are unchanged. The original combined rollback runner also has its separate conservative preflight/upper guards; those were not weakened.

401.7 cannot be used with this native service. Measure a physically safe clearance inside the existing envelope or investigate sensor reference/mechanism geometry before any separately authorized envelope review. No physical evidence currently supports raising the limit. Keep the historical value as evidence rather than silently replacing it.

## Legacy failure investigation

| Failure | Cause and resolution |
|---|---|
| Lift test | Stale fixed -180 RPM expectation; current preserved manual down_rpm is 110. Tests now verify the configured speed, including inward recovery. No runtime speed changed. |
| Mechanisms test | Same stale down-speed assertion. Updated expected configured speed; original manual/claw/Toggle behavior remains tested. |
| Command route | Expected 2200ms for the staging turn; current authored route uses 900ms. Updated the fixture only; no route parameter changed. |
| Heading diagnostics | Compared accepted Phase 6A speed-priority controller with older 180/25-gain frozen controller. Default now checks output/differential invariants and independent forward/reverse numerical fixtures. Legacy mode still compares exactly against the frozen implementation; heading-hold bypass is tested separately. No gain or driving algorithm changed. |

After these expectation repairs the entire existing matrix passes, including diagnostics default/legacy/bypass, lift, mechanisms, commands, driver, Phase 6E.1, interlock and four original candidate suites. Focused navigation, both loggers, all 16 runtime calibration selections and Optical/controller/adapter ownership tests pass. New tests cover measured geometry, immutable shadow proposals, missing/stale/moving/unmeasured rejection, independent preload requirements and the 400° boundary. These are software results, not physical scoring certification.

## Calibration and builds

Interface 9 remains standalone calibration-only. `:mode=1` through `:mode=16` plus Enter select all measurements in one build; `:mode=0` idles, `:distance=INDEX,MM` supplies a measured sensor trial, and `:retry`/`:cancel` preserve trial handling. The expanded menu test iterates every mode without recompilation. R2/Space remain capture markers, with normal driver mapping unchanged.

Build from project root with `tools/build_alliance_variants.ps1`. Red/Blue Interface 8, manual calibration Interface 9 and fallback Interface 2 retain separate artifacts/manifests. The initial Red artifact is superseded by a final Red build after the independent gate correction; both transcripts are retained. All unqualified automation and actual distance corrections remain disabled. No upload occurs in these scripts. Always clean when changing variants.

Remaining physical work: verify optical origins/yaws and unobstructed wall surfaces at the measured heights; record P16 for the measured claw envelope; survey field reference/start/goal and scoring gap; measure preload lift targets/dwell/clearance and settling; resolve P2/P3 electrical faults; qualify legal event start/stop and timer behavior; test emergency/mode/ownership transitions physically; then qualify preload separately. Match Loader sensing/protocol and a second cycle remain separate blockers. Red/Blue Optical automation remains unqualified and disabled. Roll back through the separate ac0ea25 or f0fa0cc checkpoint in a new checkout, preserving later local work; do not overwrite the original EZ project.
