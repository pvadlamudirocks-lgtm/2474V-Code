# November28 V8 Pinnacle reconstruction

Prepared2026-12-05 in a separate project. No active-project files were changed. The historical runtime is recovered exactly; the complete original10:12:20 binary/source set is not available, so this is a provenance-verified reconstruction, not a claim of bit-identical recovery of the tested executable.

## What was recovered

- Original2474V_Pinnacle_V8_Working_Baseline.zip contains only src/robot_runtime.cpp. Archive SHA256:0A4B169CA289BB49F12013D390EED80287CFD0B74B416CAE4B084BDACB5A265C. The diagnostic runtime matches those original bytes.
- 2474V_V8_Readable_Route_Rollback.zip restores that same runtime plus the earlier autonomous selector and runtime header. The selector chooses Test::pinnacle and immediately calls robot::run_lift_timing_test(true).
- 2474V_Current_Project_20261128_120510.zip supplies archived source, headers, firmware/static libraries, Makefile/common.mk and project metadata. Its newer readable runtime/selector/header were replaced only in this separate reconstruction with the archived V8 rollback. No source came from the current Dec5 working tree.
- The independent current_baseline/RECONSTRUCTED_V8_SOURCE_REFERENCE_ONLY.zip and SOURCE_PROVENANCE.txt in2474V_01_Core_UPDATED_2026-11-28.zip were recovered for comparison. Of610 common files,608 are byte-identical to this diagnostic. The other two are main.cpp's extra trailing blank line (same code) and project metadata deliberately renamed/re-slotted for isolation. This agreement supports the historical surrounding-source reconstruction; it is not a fresh original PC snapshot.
- Historical log SHA256:1DFD4639E4079DD1FCB8CC3D856776D7EF99384F132F4F6EC7EF848F66625E9A, matching the recorded original. It reports compileNov28 10:12:20, kernel4.2.1/platformV1.1.5(b18), claw open9100ms, zero route warnings and final odometry error about0.603in/0.58degrees. It explicitly says empty open field, not scoring qualification.
- The full Nov28 archive's binary reports compile11:31:03, not10:12:20. It is retained as a later artifact and NOT supplied as the original successful V8 executable. No original10:12:20 executable was identified. Newly built binaries are explicitly Dec5 reconstruction artifacts.

## Original activation mechanism — source established

Archived initialize() calls initialize_robot(), then creates a persistent competition_service. It does NOT call the V8 route. The PROS autonomous() callback posts a sequence-numbered autonomous request and remains alive only during enabled autonomous. The persistent service sees the request and requires !is_disabled() && is_autonomous(), then calls autons::run_selected(). The selected pinnacle path calls run_lift_timing_test(true). That executor again verifies live autonomous, emergency/controller/health/zero/home conditions, closes the claw, acquires autonomous ownership, sets local pose0,0,0 and begins native moveToPoint. Guarded motor output checks live autonomous throughout.

There is no Y authorization, R2-start or automatic call from driver. R2 belongs to waypoint recording. Standalone Run should enter the historical driver code, not V8 autonomous. The old main requires a callback: it has no current live-status fallback. It also marks a request seen before validating live mode, so an early unmatched request can be lost. Actual-source host tests reproduce this limitation; it was not silently repaired in this historical copy. Do not transplant this older dispatcher into the current project.

## How the successful run was initiated — evidence levels

The contemporaneous handoff prescribes normal controller Timed Run, automatic autonomous start, no Y and no arbitrary start delay. It explicitly says to release A after Timed Run selection because A is the emergency stop. Archived commands prescribe ordinary pros make, pros upload --slot3 --name2474V, then pros terminal captured with Tee-Object. An earlier R2-held24-inch commissioning test is a different program and is NOT the V8 activation mechanism.

The successful V8 raw log begins 'Transferring V5 to download channel', followed by the boot/READY banner and V8 stage4. With the CLI source examined in the preceding investigation, this is evidence of controller-path wireless terminal activity. However, the raw log contains no button/menu transcript, callback counter or competition status record. Therefore source proves that real enabled autonomous was required to execute; the handoff documents Timed Run as the operator procedure; the exact physical menu actions and whether an external switch was also present for THAT trial cannot be independently proved. The handoff is historical evidence, not an instruction to overwrite today's project.

## Comparison with today's procedure

Both the documented V8 procedure and today's requested procedure use normal match Timed Run, not Programming Skills or a custom trigger. Both require the SDK to report autonomous. Successful V8 used the same kernel/platform banner and download-channel message seen in the current investigation; these alone are not a version/transport explanation. Today's mode probe initialized by2ms but received0->5->0 with no autonomous callback. The V8 application cannot safely turn that sequence into autonomous either.

Known implementation differences: historical initialization zeroes P16 once with the lift physically at verified home; current school route deliberately adopts the existing no-homing reference. Historical autonomous uses a callback-only, earlier request dispatcher, no once-per-period guard/live fallback, old health policies and its own home staging; the current dispatcher retains newer requests and safety corrections. Historical native route is six stop/settle motions and361.67-to0 lift, not the current school route's curved approach and211.73/82.27 targets. These differences are preserved only in the diagnostic. They do not establish why the current SDK fails to deliver AUTON.

No different proven activation trick was recovered. Do not claim that opening a terminal, using Run instead of Timed Run, holding R2, or adding a delay reproduces the historical autonomous. Do not force mode bits or directly call autonomous from driver.

## Exact recovered route and configuration

Start0,0,0. Close claw; moveToPoint(0.021,20.308,3500,max65); turnToHeading(298.38,2200,max55); moveToPoint(-18.874,17.003,3500,max65); turnToHeading(213.55,2200,max55); raise361.67 and settle; turnToHeading(253.21,1800,max55); moveToPoint(-26.130,15.432,2500,max40); lower0 and settle; guarded claw open. All source stages, timeouts, tolerances and warning policies are unchanged. This V8 uses moveToPoint and turnToHeading, not Boomerang or motion chaining.

Archived PID lateral24,0.2,12 and angular3.5,0,10; track11.25, wheels2.75,450wheelRPM, P7diameter1.9585/offset+0.500, P5diameter2.000/offset+1.375. Left-6/4, right-3/2, IMU20, lift13/14/15, P16, Toggle-19, clawADI H. These are historical settings, not proposed changes to today's robot. Firmware protection, application electrical/thermal/current checks, A/disable, ownership, motion deadline and historical mechanical limits remain as archived, including the original known-baseline fault handling. They have not been qualified for the robot's current condition.

IMPORTANT: this isolated historical program resets P16 ONCE AT STARTUP and requires verified physical home; it is NOT today's no-homing school program. Its361.67degree lift and longer old path must be physically clear before a powered test. Run unloaded in an empty open area only. It also contains historical driver behavior, not today's competition driver improvements. Keep it in a verified unused slot and restore/select the current2474V competition program for normal use. Nothing here changes the current project's P16 behavior or driver code.

## Build/test results

Clean native PROS3.5.6/kernel4.2.1/LemLib0.5.6 compile and link PASS using archived headers/libraries and the installed ARM toolchain. New hot binary30296bytes; identifiers include PINNACLE NEW ROUTE V8 SPEED TEST, READY2474V and Dec5 compilation. ELF exports strong unmangled initialize/autonomous/opcontrol/disabled/competition_initialize callbacks. build.ps1 sets CLI/toolchain/temp state inside this separate project and uses ordinary pros make, no special commissioning/interface flags. No libraries were installed or changed.

Actual archived main/selector host tests PASS: initialize never starts route; enabled-autonomous callback dispatches V8; driver/disabled cannot; statuses2/6/14 authorize and0/1/3/5/7/15 reject; no callback fallback; original early-request loss reproduced. This verifies dispatch logic with mocks, not motor movement, SDK mode delivery or physical route success. Build and tests are in evidence/clean-build.txt and activation-tests.txt, source/binary hashes and callback identifiers alongside them.

All protected current-project source/header/firmware/build-file hashes were checked against a before-image. Original EZ was not modified. Only this external output directory and its separate project were written. No upload, commit, push, robot motion, firmware change or current-source edit occurred.

## If the diagnostic works

Do not immediately replace current source. Capture the same operator launch, connection topology, controller countdown and Brain state, then compare both programs under the SAME conditions: V8 slot8 versus main slot3, no-PC first or direct-Brain logging, identical actual Timed Run/field control and stable pairing. If V8 moves, its source guards establish that autonomous was delivered during that run; obtain the corresponding mode-probe/control evidence for the current run. If the main again receives no AUTON, the difference is still upstream launch/transport/timing/deployment, not evidence to copy old routes or fault policy.

If both receive genuine enabled autonomous but only V8 moves, use the first main MODE DISPATCH/AUTON ENTRY BLOCK or school reason to isolate entry/health/selection differences. A proven initialization-timing problem should be corrected only in initialization/entry, preserving current no-home semantics and driver controls. A proven release-of-A or terminal/connection difference needs an operator procedure change, not a dispatcher rewrite. No such difference has yet been physically demonstrated. Apply only the measured, authorized difference in a later current-project change; this task intentionally makes none.

## Remaining limits

The complete original successful binary/source binding is unavailable; archive provenance supports this reconstruction strongly but not absolute identity of every original local file. Exact historic button sequence and firmware inventory were not logged. Current transport/mode-signal failure remains unresolved. Current lift geometry, electrical reports and old path need physical suitability checks. See COMMANDS.md for the exact isolated build/upload/test procedure. No successful new run or competition readiness is claimed.
