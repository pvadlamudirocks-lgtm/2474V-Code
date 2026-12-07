# Geometry integration verification — December 6, 2026

## Preservation and review

Remote repository/owner verified as `pvadlamudirocks-lgtm/2474V-Code`.
Pre-change branch `pre-geometry-calibration-2026-12-06` was committed and pushed
before production edits. Full checkpoint SHA:
`e56965ce9fd4b95465fee3c6dffd58c7a16a8a62`.
`git ls-remote` matched the local commit; committed blob IDs matched all2511
selected local files with no content normalization. A verified copy plus manifest,
original Git index/HEAD and refs inventory were preserved outside the project at:

`C:\Users\vadla\Documents\Codex\2026-11-25\before-making-any-changes-verify-your\outputs\geometry-calibration-2026-12-06\before-geometry-source`

Existing tracked history was retained. Added relevant untracked source, headers,
tools, tests, documentation and textual regression/history evidence. Untracked
backup archives, .bak duplicates, executable/object/binary caches, PROS state,
host toolchains and unrelated temporary material were excluded; they remain
locally untouched. No force-push, merge, prior-branch deletion or old-source
restore occurred. Development is isolated on `geometry-calibration-2026-12-06`.

The new implementation is reviewed against that checkpoint. New constants are
centralized in `include/robot_geometry.hpp`; full values, APIs, build commands and
assumptions are in `docs/GEOMETRY_CALIBRATION_2026-12-06.md`.

## Actual verification results

| Check actually run | Result |
|---|---|
| New geometry suite, tracking selection0 |PASS|
| New geometry suite, tracking selection1 |PASS|
| Cardinal0/90/180/270 R/C transforms, world reference inverse, heading wrapping |PASS|
| Collection held-pin target to center; elevated full reach rejection |PASS|
| P8 face offset/beam/headings, pending P9/P10, disabled correction flags |PASS|
| Five exact lift knots, lower/upper/midpoint interpolation and inverse |PASS|
| Between-knot samples and595 per-reference integer-angle round trips |PASS|
| Nonfinite/invalid enum/out-of-range input; no extrapolation |PASS|
| New height targets versus degree-controller outputs |PASS|
| Mechanism height command authorization, degree target and disabled stop |PASS|
| Measured594.93 accepted by model but refused by bounded height/native commands |PASS|
| Existing geometry-shadow/preload/400-degree boundary regression |PASS|
| Existing autonomous dispatcher, entry/mode, release and authored command tests |PASS|
| Existing Pinnacle offline suite |PASS,138 synthetic checks|
| Existing curved navigation/chaining suite |PASS,32 scripted checks|
| Actual build-helper mock selection/cache tests, including tracking0↔1 |PASS|
| Existing rapid/free/guided recorder and dashboard projection |PASS|
| Existing terminal-producer overflow/contention/truncation test |PASS|
| Existing calibration analyzer corruption/missing/retry/provenance tests |PASS|
| Fourteen protected files compared against checkpoint backup |PASS,unchanged hashes|
| Existing lift/mechanism function bodies after removing only added adapters |PASS,unchanged|
| Existing autonomous authored source after removing only example comments |PASS,unchanged|
| Git whitespace check, recognizing Windows CRLF |PASS|

These are software/host contract tests, not physical robot qualification, motor
dynamics simulation or proof of field accuracy. No powered robot test was run.
Unrelated legacy suites with known obsolete driver/velocity expectations were
not rewritten or claimed newly passing.

Commands used included `tools/test_robot_geometry.ps1`,
`tools/test_autonomous_regression.ps1`, `tests/build_selection_test.ps1`,
`tools/test_rapid_calibration.ps1`, and direct host compilation/execution of
`pinnacle_offline_test.cpp` and `pinnacle_navigation_test.cpp` with their existing
executor/navigation sources. Relevant logs and source-preservation proofs are
in `docs/geometry-calibration/evidence/`.
The whitespace check uses `git -c core.whitespace=blank-at-eol,blank-at-eof,space-before-tab,cr-at-eol diff --check`
so PROS/PowerShell-generated CRLF build-state records are recognized correctly.

## Pre-existing fixture issues found and resolved

The existing dispatcher host fixture did not supply `begin_auton_capture` /
`end_auton_capture`, although current competition-day production main already
called them. Added fixture counters/stubs and verified paired calls in actual
dispatcher scenarios. Production main was not changed.

The existing producer host fixture lacked competition APIs introduced by the
existing replay writer. Added a host-only `tests/rapid_mock/pros/misc.hpp` for
that fixture. Queue/overflow/contention assertions now run successfully. Actual
production telemetry implementation was not changed. These fixture fixes do not
establish that every replay behavior was physically qualified.

## Native PROS builds actually completed

Installed PROS CLI3.5.6 / kernel4.2.1 / LemLib0.5.6 were used through the existing
build helper. Both clean builds compiled actual application sources, linked
successfully and generated V5 binaries:

1. Interface2,Calibration0,Alliance0,TrackingGeometry0: normal/default selection.
2. Interface9,Calibration0,Alliance0,TrackingGeometry1: calibration-only candidate.

Initial sandbox execution could not create the MSYS Windows named object; this
was an execution-environment permission failure before compilation. The same
authorized workflow outside that sandbox completed successfully. No dependency
installation or source workaround was required. The second build used MAKEFLAGS
`-j4` for parallel compilation; this is not a runtime change.

Default hot binary SHA256:
`12ACDDF7D6009F95541652DC5EADECCC133E10A73BBCE8489BF692A7BA6B05FA`.
Cold binary SHA256:
`FDBA499F9AECE5E94C3CF1E1807F9482ED8495EFF1EA29D2145C9E8B075E14F6`.
Candidate binary hashes and exact flag selections are in the preserved build
selection JSONs. Both artifact sets were preserved outside the project. The
verified default bin/object/dependency files and selection state were restored
after candidate compilation; experimental binaries were not left as the active
local build. Source still defaults to existing offsets. Nothing was uploaded.

## Remaining physical qualification and assumptions

- C is geometric, not a verified effective pivot; default legacy odometry is not
  newly declared a qualified C-world frame. P7 contact/slip behavior remains open.
- Right axle Y alignment is assumed. The full chassis corner asymmetry remains.
- P8 Y assumes the5.50in measure was backward from front-left edge; nominal pitch
  and high-mounted wall visibility still need physical checks.
- P9 is absent; P10 mounting survey is pending. Old P10 values are not silently
  reused. No automatic pose corrections were enabled.
- Full held-pin X/Y reach is known only at collection. Only longitudinal reach
  was additionally reported at179.39; no elevated full profile was invented.
- P16 zero repeatability was reported physically checked. Automatic homing and
  loaded/high-angle travel qualification remain incomplete. The594.93 model
  endpoint is calibration coverage, not permission to increase existing limits.
- Current routes, scoring targets, PID, mechanism speeds, fault guards, watchdogs,
  ownership and manual driving were preserved. Manually repositioned IMU/odom
  changes during measurements are not classified as unexpected motor motion.
- Professional lab motor/wiring inspection and historical SDK reports remain
  separate evidence; no electrical protection was removed.

## Rollback

The complete preserved source/evidence checkpoint is available on the dedicated
pre-geometry branch and in the external backup above. Inspect or restore it in a
separate checkout rather than overwriting newer local work. To retain this code
but select fallback tracking, build with `-TrackingGeometry 0` (the default).
No robot upload is included in rollback/build commands for this task.
