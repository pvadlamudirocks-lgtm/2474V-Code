# Driver Optical Toggle — December 3, 2026

Preservation checkpoint e29e7937fffa923d58bfefc95b786f55c81e5804 remains on preservation-optical-2026-12-03. Development occurs on optical-driver-development-2026-12-03.

## Ownership and autonomous separation

P18 is the new optional Optical Sensor. Source assignments confirm it is unused by existing constructors; physically confirm wiring before connecting it. P11/P12 Flex and P17 arm are disabled configuration reservations, without live motor constructors in chassis.cpp. Their assignments are unchanged. P2/3/4/6 drive, P5/P7 trackers, P8/P9/P10 distance, P13/14/15 lift, P16 rotation, P19 Toggle, P20 IMU remain unchanged. ADI H remains claw.

The driver mechanism service reads the optional Optical Sensor at 50 ms intervals. The existing recorder task takes a nonblocking snapshot and prints diagnostics at 250 ms outside the mechanism lock. The service computes an automatic request in the same serialized mechanism path; Mechanisms::driver_tick performs the only final write, after its existing hardware/owner checks. B/X override automatic requests immediately; both held means zero. The auto controller requires a confirmed target before recovering from manual override, timeout or sensor fault, then a newly confirmed wrong color before seeking again.

Diagnostic enum values: color 0 unknown, 1 Red, 2 Blue; auto_state 0 idle, 1 seeking, 2 target reached, 3 manual override, 4 timeout, 5 sensor fault. OPTICAL auto_cmd is the automatic request; existing ROUTE TOGGLE cmd reports the final accepted software request including manual override. Neither field claims measured motor motion or actual stopping accuracy.

Autonomous is an unconditional veto in both the adapter and pure controller, for every alliance and color. The adapter returns before any Optical API calls in autonomous. Existing auton_toggle/auton_tick and recordedToggle are untouched: power, direction, duration and lack of Optical dependency are preserved. Automatic cancellation occurs under the mechanism mutex during stop/revoke transitions. No competing task was added. Disable, controller failure, faults and owner changes retain existing stopping behavior. No Toggle action was added to Pinnacle.

Automatic actuation is disabled: optical_toggle.hpp config.qualified=false, direction=0, and all required timing values are zero. Classification is separately uncalibrated with NaN hue/saturation thresholds. No physical calibration is invented. Alignment compensation is not implemented/enabled; qualify basic stopping before any later compensation work. Raw non-actuating driver diagnostics remain available even with no classified color. Interface 9 suppresses automatic output and retains all calibration menu modes.

## Calibration

Connect the confirmed free P18, mount rigidly with a repeatable view of the Toggle color surface and avoid glare/adjacent objects. First keep automatic qualification false. Use ordinary driver with neutral controls and save OPTICAL log lines: target, hue, saturation, proximity, interpreted color, validity/errno, auto state and command. Verify actual B/X direction manually using existing controls with safe clearance. Test red hue around 0/360, blue, background, no object, lighting changes and sensor removal. Enter measured hue ranges, minimum saturation/proximity and illumination in optical_toggle.hpp; set classification.calibrated only after repeatable separation. Set integration time and sample interval consistently; current 20 ms integration and 50 ms sampling are diagnostic settings, not physical qualifications.

Next measure confirmation/rearm times, maximum safe seeking time and invalid-reading allowance; qualify direction and stopping overshoot with the mechanism unloaded then representative loads. Enter Config values only from that evidence. Use 127 magnitude as specified. A wrong color must remain stable through rearm before seeking; target must remain stable through confirmation before stopping. No-object idle never starts; transient invalid readings during an authorized seek are bounded by invalid_limit and overall timeout. Auto qualification must remain false until all physical acceptance is complete. The user must explicitly authorize any future autonomous color integration; this task does not provide it.

## Builds and slots

One shared source uses VALKYRIE_ALLIANCE 0=manual, 1=Red, 2=Blue, independent of interface/calibration. Startup prints alliance, and OPTICAL diagnostics repeat it. No touchscreen selection is required.

```powershell
Set-Location 'C:\Users\vadla\Downloads\2474V-LemLib-2E'
& .\tools\build_alliance_variants.ps1
# Individual examples; always clean when changing macros:
& .\tools\build_pinnacle.ps1 -Clean -Interface 8 -Alliance 1
& .\tools\build_pinnacle.ps1 -Clean -Interface 8 -Alliance 2
& .\tools\build_pinnacle.ps1 -Clean -Interface 9 -Alliance 0
```

Artifacts and binary hashes are preserved separately in work/alliance-artifacts/{red,blue,calibration,fallback}. Interface 8 remains route-locked. Interface 9 cannot acquire autonomous output. Suggested slots only: 1 Red, 2 Blue, 3 calibration, 4 fallback; the user chooses final slots. No upload has been performed. After physical qualification and slot confirmation, rebuild the intended variant cleanly then use the installed PROS CLI `pros upload --slot N`; never upload whichever variant happens to be in bin without checking its manifest. Preserve calibration interface 9 as a separate build.

Future operator-only commands, using the proposed slots (change them before use if the team chooses differently):

```powershell
$pros = "$env:USERPROFILE\AppData\Roaming\Code\User\globalStorage\sigbots.pros\install\pros-cli-windows\pros.exe"
# Red, then operator upload after checking all gates/slot:
& .\tools\build_pinnacle.ps1 -Clean -Interface 8 -Alliance 1
& $pros upload --slot 1 --name '2474V Red'
# Blue:
& .\tools\build_pinnacle.ps1 -Clean -Interface 8 -Alliance 2
& $pros upload --slot 2 --name '2474V Blue'
# Standalone measurement program:
& .\tools\build_pinnacle.ps1 -Clean -Interface 9 -Alliance 0
& $pros upload --slot 3 --name '2474V Calibration'
# Existing default diagnostic/fallback (not an independently certified match route):
& .\tools\build_pinnacle.ps1 -Clean -Interface 2 -Alliance 0
& $pros upload --slot 4 --name '2474V Fallback'
```

These commands are instructions only and were not executed. They do not qualify an unmeasured route or motor fault.

## Verification and rollback

Focused tests cover classification, Red wraparound, proximity/saturation rejection, both alliances, buttonless seeking, target confirmation, rearm, manual override recovery, invalid reading stop, timeout and unconditional autonomous rejection. Existing Pinnacle focused suites and driver exhaustive suite are rerun after integration. Legacy failures remain distinguished by the original backup comparison. Full native build results and artifact manifests accompany this report.

To roll back implementation, use the preserved checkpoint branch in a separate checkout and clean-build the desired selector. Do not reset or replace the current worktree over later edits. The preservation branch and historical EZ/V8 branches remain untouched. This implementation does not claim physical color accuracy, stopping accuracy or competition readiness.
