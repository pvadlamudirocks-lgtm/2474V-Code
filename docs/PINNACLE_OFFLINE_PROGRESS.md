# Pinnacle offline progress — 2026-12-01

## Baseline
- Authoritative brief: Downloads/2474V_Pinnacle_Codex_Implementation_Brief.md.
- Verified SHA-256 backup: backups/pinnacle-offline-20261201-205407/original-source-config.zip (788 entries), manifest.csv and Git status/HEAD alongside.
- Existing user changes retained. Original EZ-Template reference untouched.
- Current default selector remains lift_drive_overlap. No upload or physical qualification.
- Native feedback candidate inspected; its runtime predates current changes. Reuse pure helpers, not wholesale replacement.
- Baseline tools/test_auton_commands.ps1 fails compiling its generated authored_pinnacle.hpp: extraction now includes additional recorded routines without their declarations. Do not restore old code to satisfy stale tests.

## Work checklist
- [x] Inspect brief, live configuration, runtime, candidate, backup.
- [x] Compare latest source export hashes: all 628 export files matched before edits.
- [x] Phase 1 opt-in passive calibration, raw sensors, relative measurements, timing.
- [x] Phase 2 validated range geometry and bounded optional docking.
- [x] Phase 3 locked executor/native adapter, shared deadline, strict release and handoff.
- [x] Phase 4 host regressions, PROS compilation/linking, preservation checks and handoff documentation.

## Current checkpoint
- Added pinnacle_offline/config/logger headers, pure geometry/capture rules, native read-only logger, locked executor and composition adapter. Existing source changes restricted to additive recorder integration in robot_runtime.cpp and selector 8 in autons.cpp.
- Real installed PROS clean builds compile/link selector 8 with calibration and preserved default selector 2 with calibration off. Sandbox MSYS kernel-object restriction requires reviewed unsandboxed build; build script keeps settings and output within project.
- New pure host suite: 144 checks passed after clearance, docking, optional-cycle and cleanup coverage was expanded.
- All four original native candidate suites passed (78 candidate PASS lines).
- Driver exhaustive test, Phase 6E.1 and interlock passed. Legacy lift, mechanisms, command and diagnostics tests fail; exact backup rerun in work/pinnacle/baseline proves pre-existing failures. Do not change existing behavior to satisfy stale assertions.
- Latest pure suite: 144 checks passed; logger modes 1 and 9 passed. All four legacy failures reproduced from the exact backup. Final native builds and package integrity evidence are in work/pinnacle*. No upload.
- Documentation: docs/PINNACLE_CALIBRATION_AND_HANDOFF.md and docs/PINNACLE_VERIFICATION_REPORT.md. Physical-only measurements/qualification remain intentionally pending, with all new gates false.
- Packaging checkpoint: 842 source/evidence archive entries verified against SHA-256; separate original backup copy matches its original hash. Final outputs are in C:/Users/vadla/Documents/Codex/2026-11-25/before-making-any-changes-verify-your/outputs. See work/pinnacle/package-verification.json for archive hashes and coverage. No implementation remains pending offline; do not restart completed phases. After any interruption during final packaging, compare the current build transcripts and package manifest before reporting completion.

## Resume rule
Read this file and current source before continuing. Do not repeat backup or replace current files with candidates. Preserve original src/chassis.cpp, all driver files, main.cpp, legacy V8 and existing fault policy. Unmeasured values stay invalid; new native route stays locked.

Finalized December 2, 2026: both final clean PROS builds completed successfully; default selector 2/calibration off left in bin. All feasible offline phases complete; physical qualification remains locked.

December 3 Optical task: checkpoint e29e793 preserved remotely; development branch optical-driver-development-2026-12-03. Existing second-pass focused suites pass (138 offline, 32 navigation, logger 1/9, menu, exhaustive driver). Driver-only Optical adapter and sole-writer integration added; all actuation/classification qualifications remain false. Autonomous timed Toggle unchanged and tested at 395ms. Alliance clean variant builds/full matrix in progress; no upload.

December 3 final: Optical integration/tests complete; all four final clean PROS builds passed and artifact/source hashes verified. Full matrix has only the four reproducible existing failures. Package and implementation commit/push are the final preservation steps. Original checkpoint and reference remain preserved.

Geometry/shadow/preload task: user geometry preserved as f0fa0cc and backed up before edits. Shadow proposals and actual-application veto implemented; preload review/competition qualification separated from full loader route. Dedicated lift target rejects >400 degrees. All four legacy failures diagnosed as obsolete expectations and repaired in tests only; full/focused/Optical suites pass, including all 16 menu selections. Four native variants linked; final Red supersedes its first gate implementation. Artifact hashes verified and measured block/footprint preserved. Final package and GitHub push are the remaining preservation steps; do not redo implementation. All physical qualification and loader authorization remain pending/disabled.
