# Override authoring and field qualification — 2026-12-07

## Changes
The new field-stack path is distinct from Match Loader pickup. Use `robot::pinnacle::author::fieldCollectionClose(pose, lift, measuredDwellMs, timeoutMs)` only after a valid collection-open phase. It requires independent `Plan.field_pickup_qualified`, the existing route/frame gates, stationary pose/heading/lift checks, native clamp gate and measured claw dwell. On completion the actual clamp pose becomes the extraction-clearance reference. The existing measured retreat/extraction gates before raising/turning remain. A genuine Match Loader close still requires its existing explicit handoff signal; adding a field collection qualification never authorizes loader handoff removal. Do not label a human-loaded stack as a field pickup.

The existing offline executor already supports surveyed straight and Boomerang motion, reverse direction, compatible early-exit chaining, progress-triggered lift overlap, and measured clearance regions. New convenience helpers:
- `author::transitRaise(from,to,timeout,speed,corridor,entryLift,targetLift,clearance,trigger,reverse)`: preserves the existing progress, straight-corridor and lift gates.
- `robot::override_author::Profiles`: fast_transit, controlled_approach, precision, loaded. Speeds default invalid until reviewed; use each profile with straight, turn, boomerang, transitRaise. Boomerang still requires explicit Navigation path, regions and qualification; the last segment must settle. No new swing command in this executor.
- `Plan.separate_third_profile` and `Plan.third`: optional independently measured third score gap, clearance lift and score lift; defaults retain the original shared stack profile. Optional third cycle retains measured duration and remaining-time margin gate.
- `bindStages(plan, staticArray)`: attaches static-lifetime stages, does not approve anything.
- Native `PINNACLE STAGE index=... action=... ms=... result=...` telemetry: records elapsed time and outcome once per started stage. Index is zero-based; action ordinal maps to Action enum. This records executor completion, not proof of physical scoring. Existing endpoint diagnostics remain. Optional third cycle that never starts has no started-stage record.

## Authoring order
Use the physical survey document rather than the odometry recorder as target truth. The three separate input templates are docs/override-field-template.json, docs/override-field-template-auto2.json and docs/override-field-template-skills.json. Fill actual width, length, measured R or explicit C target, heading, chosen pin/goal and obstacles. A planned waypoint is not a measured one. Run the planner as documented in OVERRIDE_DEVELOPMENT_PREP.md; do not import its planning-only text as a LemLib follow asset.

Auto 1 and Auto 2 use the same field pickup implementation, with different selected objects and surveyed approaches. Design the first score independently; then collection-open pose, clamp pose, backward extraction, safe lift transition, goal approach, score and retreat. Add a second stack only after the first cycle is verified and its measured time budget fits. If two pickups need different lift/retreat profiles, the current shared pickup bounds must be conservative and physically validated; do not force one unmeasured common value. Score profile 3 can differ from score profile 2.

Skills: editable offline survey/planning scaffold only. Native offline executor still enforces 15-second deadline, at most three scores and 64 stages; a proper skills executor/authorization review is still required. Do not change a duration constant to claim a validated Skills routine.

## Verification
Host g++ C++20: 167 Pinnacle offline checks pass with VALKYRIE_TRACKING_GEOMETRY=0 and again with =1; 32 navigation checks pass. Synthetic fixtures are not field qualification. Test inputs were reconstructed from the archived source plus Codex geometry changes and matched relevant Git blob hashes. Existing navigation switch warning remains (navigate handled before switch). Native telemetry adapter edit was source-reviewed, not compiled for PROS here. No native binary, robot upload, default selection, gains, tracking defaults, motion authorization, or physical qualification flags changed.

Run locally in the project root:
```powershell
git status --short
git fetch origin
# Only if working tree is clean; otherwise preserve local edits first.
git switch override-development-prep-2026-12-07
# If no local branch exists: git switch --track origin/override-development-prep-2026-12-07
node tools/override_planner.cjs self-test
# Use the existing installed host GCC and project test wrapper:
powershell -ExecutionPolicy Bypass -File tools/test_pinnacle.ps1
# Existing native clean build helper, preserve default selection:
powershell -ExecutionPolicy Bypass -File tools/build_pinnacle.ps1 -Clean -Interface 2 -Calibration 0 -Alliance 0
```
Check output, stop on any failure. The helper's local compiler path must exist. Review compilation before any upload. If branch already exists locally, use a fast-forward-only update; do not overwrite dirty files.

## Remaining work
No new route is selected or executable without measured field/route inputs and genuine physical qualification. Existing Interface2 school preload selection unchanged; Interface8 offline route remains locked; Interface9 passive only. Existing compile-time straight/reverse/turn/diagonal/Boomerang/swing/chaining diagnostics remain available in src/autons.cpp, not a new runtime powered test menu. Do not treat passive recorder modes as powered tests. Genuine competition callback/mode probe, independent odometry validation, P8 visibility, load-dependent lift reach, clearances and timing remain physical blockers. Expanded Skills execution, runtime powered test selection, and detailed measured endpoint comparisons still need separate review. No new automatic distance resets.
