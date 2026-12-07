# Override development prep — December 7, 2026

Base: b85a10321113e520e701be8c8a005c98f7e0aed5. This additive branch does not change any compiled robot files, current routine, driver, calibration gates, or tracking defaults. No upload. The prior checkpoint remains intact.

## Fast route-authoring workflow

Use the Vex measurements Google Doc first. Physically measured inside field X/Y, clockwise heading from +Y, inches. Do not use manually recorded odometry as target truth.

From project root (Node.js 18+):

```powershell
node tools/override_planner.cjs self-test
Copy-Item docs/override-field-template.json .\survey-auto1.json
# Fill actual width/length, all waypoint values and obstacles; do not use nominal values as measured.
node tools/override_planner.cjs plan survey-auto1.json override-auto1-draft
```

The output directory must not already exist; this prevents overwriting evidence. The planning file is editable in JerryIO using its text metadata import; select VEX Gaming Positioning System, inches, Override field. Geometry of the editor path is centered on the measured field, not 144 inches by default. The generator's metadata schema was checked against JerryIO 0.11.0 source (MainApp.ts, Path.ts, Unit.ts, PathDotJerryioFormatV0_1, Asset.ts). Browser import/roundtrip is not verified in this environment. If the editor rejects it, manually enter review.json field_C coordinates minus width/2 and length/2 in JerryIO. The built-in field picture has its own perimeter scale; confirm alignment against actual goal positions. Do not deploy DRAFT.path.jerryio as a LemLib asset: the file is for planning only, not a pure-pursuit path. Straight connections are editable suggestions, not collision-free routes.

To inspect exported edited path, retain metadata:
```powershell
node tools/override_planner.cjs import edited.path.jerryio edited-field-controls.json survey-auto1.json
```
Import returns field coordinates, including curved control handles and endpoint headings. Curves are NOT silently converted into native motion commands. Review them and add explicit target poses. No automatic robot upload.

## Target kinds
- red_dot: measured physical pose of R, converted to geometric C using robot_geometry.hpp.
- center: explicit geometric C position (not yet qualified as runtime odometry origin).
- collection_pin: actual chosen pin center, h = intended robot facing, lift_deg must equal 0. Uses measured held-pin offset.
- held_pin: elevated pin center target requires separately measured pin_from_R {x,y}, reach_measured:true and lift_deg. Do not assume high-lift reach.
- reverse:true marks reverse intent, not permission. h always robot forward orientation.

For Auto 2 or Skills copy the template and change route/waypoint IDs and objective order. Skills selects the skills field image. All route inputs remain unset. Include obstacle AABBs with id,minX,maxX,minY,maxY; screen_margin_in is an explicit analyst choice. Screening uses rotated chassis corners and a conservative AABB at 0.5-inch/3-degree sampled straight transitions. It excludes claw/load, intermediate true Boomerang trajectory, turning center uncertainty and actual swept clearance; a clean screen is not permission to drive.

## P8 shadow worksheet
Optional p8_surveys entries use wall left/right/near/far, red_dot:{x,y,h}, ruler_in (perpendicular optical face to wall), raw_mm (five or more raw readings), clear:true only if observed. Report median/spread, invalid count, projected bias, geometry residual and diagnostic R axis. No automatic reset; wrong-facing, ambiguous or steeply oblique beam and fewer than five valid readings reject. Never convert an invalid reading into a measurement. P9/P10 remain absent/pending.

## Existing capability audit
- include/auton_commands.hpp exposes point/heading/pose params and lift height adapters. src/auton_commands.cpp currently enforces one-score sequence, calibration-only pose approach, precision/arrival checks, and rejects swing/toggle. Do not pretend generic multi-score commands are accepted. Height raise ceiling is additionally constrained by executor preflight (396 deg in this legacy route).
- include/pinnacle_authoring.hpp already exposes straight, turn, boomerang, lift, liftHeight, close, score, collectionOpen, wallCheckpoint, dock. Its executor is the better candidate for multi-score route qualification; stage arrays must have static lifetime. include/pinnacle_config.hpp retains all review/physical authorization gates false, including automatic distance application.
- Existing Interface9 is passive calibration, not powered motion authorization. Existing recorder, telemetry and offline capture are retained for diagnostics. Use independent physical endpoint measurements.
- Current production Interface2 school preload and all native motor/competition guards are unchanged. Physical mode-probe verification remains unresolved.

## Verification
21 pure-function checks executed against the actual base geometry header in the authoring environment. Tests cover R/C rotation/inverse, lowered pin alignment, invalid elevated reach, unset field inputs, obstacle screening, metadata round trip, range validity and wrong-wall rejection. Run the same tests locally via Node. Native PROS builds were verified by Codex at the base commit; not rerun here. These added files are outside src/include. No changes to production command executor, motion chaining, runtime powered test menu or telemetry were made here. Those remain future targeted work once their native adapters and physical gates are inspected; do not bypass them.

References: https://docs.path.jerryio.com/docs/formats/LemLibFormatV0_5 and https://github.com/Jerrylum/path.jerryio/tree/main/src.
