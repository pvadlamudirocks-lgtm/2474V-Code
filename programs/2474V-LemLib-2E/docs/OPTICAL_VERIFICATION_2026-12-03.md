# Verification and current-state audit

## Previously completed work preserved

Checkpoint e29e7937fffa923d58bfefc95b786f55c81e5804 was verified remotely before this development branch. It includes current manual settings and the installed Pinnacle second-pass patches. Inspection confirms native moveToPose parameters (forward/reverse, lead, drift, speed and early exit), curved qualified-region/progress lift service, compatible chain transitions, return lowering, current rather than historical clearance checks, separate collection/preload/stack front profiles, strict clamp pose/heading/lift/stationarity gate, and independent diagnostic/field authorization. Interface 9 has runtime menu selection and rejects autonomous acquisition. These implementations were reused rather than replaced.

Focused current-source results: 138 offline checks, 32 navigation checks, logger modes 1/9, calibration menu and 65,025 joystick pairs / 65,365 assertions passed. The current counts differ from earlier first-pass counts because later installed patches changed their fixtures; older claims are not substituted for current runs.

## New work

Optional Optical API adapter on P18; pure classification/state controller; single driver mechanism writer integration; immediate B/X override; stop cancellation under mechanism mutex; unconditional autonomous veto before sensor calls; alliance macros and clean variant/artifact scripts; focused controller and actual mechanism integration tests; source comparison and physical handoff documents. Existing timed autonomous Toggle code was not changed.

Controller tests pass for all three compile-time alliance configurations. They cover Red wraparound, valid Blue, low saturation/proximity, invalid hue, initial wrong-color stable confirmation, buttonless seeking, target stop, rearm, manual override, target-first recovery, invalid-reading stop, timeout, authorization loss and all colors/Red/Blue targets during autonomous. Mechanism test passes for automatic driver command, X/manual override, both-buttons zero, rejection of driver_tick while autonomous, and unchanged 395ms autonomous pulse without Optical reads. Static port-map validation includes active and reserved ports; distance-map validation reserves P18 as well.

The actual Optical adapter is also host-tested with stubbed installed API signatures: P18 address, 50ms sampling spacing, raw diagnostic snapshot with automatic output disabled, missing sensor continuity, authorization cancellation and zero sensor API calls in autonomous all pass. Diagnostic printf was moved out of the driver service into the existing recorder task after a nonblocking mutex snapshot. The final variants are rebuilt after this correction. This test validates software/API call behavior, not sensor physics.

## Existing regression failures

Full test_pinnacle.ps1 matrix: Pinnacle, both loggers, driver, Phase 6E.1, interlock and all four original candidate suites pass. Lift, mechanisms, diagnostics and command-route expectation tests fail with exit 3, matching the previously recorded untouched-backup failures. The runner needed its new pinnacle_navigation.cpp link dependency added; this was a harness correction, not a robot behavior repair. No existing driver tuning or mechanism speed was changed to satisfy stale expectations.

Warnings in installed second-pass source include a switch warning for navigate (handled before that switch) and boolean narrowing in mode-state construction. Builds can succeed with these warnings; they are not represented as physical test results.

## Physical work pending

Optical mounting, wiring, classification thresholds, illumination, direction, safe confirmation/rearm/timeout policy and stopping overshoot remain unqualified. All automatic actuation gates remain false and classification is uncalibrated. Future autonomous color seeking is explicitly excluded. P2/P3 faults remain unresolved. Native field route, coordinate frame, clearances, sensor profiles and release success still require physical qualification. No upload occurred.

Protected checkpoint hash checks pass for chassis/PID/odometry, all current driver source, main.cpp, mechanism configuration and LemLib.a. The original EZ reference was read only. Actual content hashes show local EZ main/subsystems/header/library differ from the frozen branch; the report does not call either source a newly physically verified robot state.

Native build transcripts and per-variant manifests provide the authoritative build completion results. Separate Red/Blue Interface 8, manual Interface 9 calibration and manual Interface 2 fallback binaries are preserved by build_alliance_variants.ps1. No competition qualification gate is enabled by those builds.

Build milestones: Red Interface 8, Blue Interface 8 and manual Interface 9 calibration compiled and linked successfully with actual PROS; fallback Interface 2 final build also succeeded. The original pre-integration Interface 9 result was collected successfully. No upload occurred.

Final result: all four clean PROS variants compiled and linked after the logging correction. Binary hashes and every recorded source hash match current files. Fallback Interface 2 is left in bin. Current source is physically unqualified and no upload occurred. Exact binary manifests accompany the evidence archive.
