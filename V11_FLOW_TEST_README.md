# V11 FLOW TEST — derived from V8 editable route

V8 measured 9.10 s, odometry XY error 0.603 in, heading error 0.58 deg (one trial). Preserve V8 backup. No PID, slew, coordinates, speed caps, final scoring hold or lift targets changed. Existing diagnostic-only safety/health policy retained, including baseline motor fault exceptions.

## Test A (default):
- Initial straight: normal settle to retain pin clearance.
- Initial turn: minSpeed 15, earlyExitRange 3 deg.
- Transit: minSpeed 25, earlyExitRange 0.60 in.
- Raise alignment, raise wait, goal alignment and final approach: original sequence.
- New header include/pinnacle_route.hpp contains the editable settings.

This is selective early exit, not continuous trajectory following. LemLib may briefly zero output between moves. The existing transit pose and heading gates remain, but physical clearance must be verified independently. Test on empty open field, unloaded, with supervisor, disable/A ready. Stop if motion/clearance is abnormal.

## Test B (optional, only after A and clearance validation):
Set overlap_raise_and_goal_turn = true in include/pinnacle_route.hpp. This overlaps lift raising with the existing goal-alignment turn at the staging point. It does NOT raise while translating toward pins. Verify the entire swept robot/lift envelope before enabling. Final drive waits for lift settlement, clearance and goal alignment; failures stop. No other parameters changed. Test unloaded on clear field first.

## Acceptance
Repeat from identical physical start. Compare V8 9.10 s against each run, measured XY/heading, physical position and mechanism clearance, route warnings, motor flags and any overshoot. One faster run is not repeatability. No actual scoring qualification until loaded tests with verified clearance and hardware health. Persistent motor fault flags and odometry/physical discrepancy remain unresolved.

Restore: extract 2474V_Pinnacle_V8_Working_Baseline.zip into the project, pros make and upload slot 3. Unused new header may remain; original runtime does not include it.
