# Phase 2A hardware configuration audit

Audit date: 2026-11-25. Source evidence is the local, read-only project at
C:\Users\vadla\Downloads\2474V Startup Recovery. This is a source audit,
not a physical wiring or motion qualification.

## Reference identity and files inspected

Local HEAD: 82b77ae1fbfc3ee46d071ce33112312876abcd47.
Requested frozen reference: pvadlamudirocks-lgtm/2474V-Code,
branch ez-template-final-checkpoint-2026-11-25,
commit bf8f7984f09448589ccc67e9e4d6c59a2722ae6d.
That commit is not present in the local object database. No fetch, checkout,
Git-state mutation, or remote write was performed. Local source must not be
represented as verified identical to that frozen commit.

Inspected relevant sections of:
- src/main.cpp: hardware constructors, tracker attachments, lifecycle, driver mixing.
- src/autons.cpp: default_constants and tracking diagnostics.
- include/subsystems.hpp: wiring, polarity, enable flags, limits and safety settings.
- src/subsystems.cpp: actual constructors, lift writes, P16 normalization, claw and Toggle.
- include/lift_calibration.hpp: limits, presets and validation flags.
- patches/EZ-Template/drive.cpp: tracker side/offset handling.
- include/EZ-Template/tracking_wheel.hpp and include/EZ-Template/drive/drive.hpp.
- include/EZ-Template/motion_output_safety.hpp.
- Makefile and project.pros: patch integration, exclusions and dependency metadata.

## Verified source settings

| Device | Source configuration | Phase 2A treatment |
|---|---|---|
| Left drive | Signed ports {-6, 4} | Preserved in registry |
| Right drive | Signed ports {-3, 2} | Preserved in registry |
| Drive cartridges | Blue, 600 RPM | Explicit native MotorGears::blue |
| External gearing | Motor/wheel ratio 600/450 | Native Drivetrain uses wheel RPM 450 |
| Drive wheel diameter | 2.75 inches | Preserved |
| Vertical tracker | P7, effective diameter 1.9585 inches, ratio 1 | Preserved calibration |
| Horizontal tracker | P5, effective diameter 2.000 inches, ratio 1 | Preserved calibration |
| IMU | P20 | Reserved |
| Top lift | P13, green 200 RPM, positive native handle, command sign -1 | Registry only |
| Left lift | P14, green 200 RPM, positive native handle, command sign +1 | Registry only |
| Right lift | P15, green 200 RPM, positive native handle, command sign -1 | Registry only |
| Lift sensor | P16, native reversal false, software sign +1 | Registry only |
| Lift scaling | Centidegrees / 100, sensor/output ratio 1, external gearing 1:1 | Documented, not executed |
| Claw solenoid | ADI H; source open-output constant true | No ADI object or write |
| Toggle | P19, green 200 RPM, native reversed true, command multiplier -1 | Registry only; no second motor |

Lift reversal flags in the original header are applied in the output writer,
not in the positive-port motor constructors. Applying them at both layers would
double-invert the motors. Toggle uses both native reversal and an additional
semantic direction multiplier; these are separate settings.

Four drive motors are configured, not six. Physical motor count and wiring must
be confirmed before enabling anything; no additional motors were assumed.

## Tracker offsets and direction

Source constructors use positive ports P5/P7, corresponding to unreversed
rotation sensors in EZ-Template 3.2.2. No later tracker reversal setter was found.
Source offset magnitudes are horizontal 2.000 inches and vertical 0.125 inches.

The executable initialization attaches horizontal_tracker through
odom_tracker_front_set and vertical_tracker through odom_tracker_left_set.
The local patched drive.cpp negates LEFT offsets and leaves FRONT positive.
Thus the source's effective EZ offsets are P5 +2.000 and P7 -0.125 inches.
However, main.cpp comments say BACK P5 / RIGHT P7. Older autons.cpp diagnostic
comments also mention +1.400 / -0.800, which do not match current constants.
These conflicts are not resolved by guessing. Physical placement and distances
remain unqualified, and neither candidate is fed into an operational chassis.

Installed include/lemlib/chassis/trackingWheel.hpp and the exact v0.5.6
[tracking-wheel implementation](https://raw.githubusercontent.com/LemLib/LemLib/v0.5.6/src/lemlib/chassis/trackingWheel.cpp)
were checked. LemLib takes a signed distance directly: vertical LEFT negative /
RIGHT positive; horizontal BEHIND negative / AHEAD positive. Rotation travel is
centidegrees scaled by wheel circumference and gear ratio, without a side-based sign flip.

The v0.5.6 [odometry implementation](https://raw.githubusercontent.com/LemLib/LemLib/v0.5.6/src/lemlib/chassis/odom.cpp)
requires forward-positive vertical travel and LEFT-positive horizontal travel.
At heading zero its global X change is minus horizontal travel; global Y follows
vertical travel. For a pure clockwise rotation, its equations require wheel travel
equal to minus signed offset times heading change in radians.
This is why sensor polarity cannot be inferred solely from offset sign or copied
blindly. Original false reversal flags are retained as reference data; qualified
LemLib direction fields remain unset.

Canonical coordinates remain inches: front at 0 degrees, right at 90, back at 180,
left at 270; +Y forward and +X right at heading zero. Native LemLib is retained.

## Optional hardware and conflicts

- Arm: disabled P17, green cartridge, not reversed; rotation sensor unbound (0).
- Flex: disabled P11/P12, left not reversed, right reversed. Source constructors
  omit cartridge selection; no physical cartridge assumption is introduced.
  Old comments mention P8/P9/P10 and are not current assignments.
- Toggle second port: 0, unbound.
- Claw distance and lift-height distance: 0, unbound. No localization distance
  sensor port is supplied. Old P11/P12 distance placeholders are excluded by
  the original Makefile and conflict with disabled Flex reservations.
- Legacy flip output ADI B is unverified; general pneumatics flag false.
  Home command switch ADI C is disabled; actual bottom limit switch is unbound.
- ADI H claw has its own availability path. Its true open-output constant and
  actual writer disagree with the comment claiming OFF opens / ON closes.
  Preserve the source constant as evidence; physically verify semantic polarity
  before any later pneumatic actuation. Do not energize it during this phase.
- Lift source maximum is 3000 degrees; intake 38.5, alliance goal 1 is 32.1.
  Other scoring presets are NAN. Header flags claim calibrated limits while
  lift_calibration::enable_limits and hold_validated are false. These belong to
  different paths and need reconciliation before the lift migration.

## Required physical qualification

Measure drivetrain track width (left/right wheel centerline separation).
Confirm tracker locations relative to the rotation center and both perpendicular
offset magnitudes. Confirm four-versus-six drive motors, signed drive directions,
and passive P7/P5 sensor deltas for forward/left travel and clockwise rotation.
Preserve calibrated diameters unless new measurements justify a reviewed change.
Confirm wheel/traction arrangement before horizontal-drift tuning.
Later mechanism work must also qualify lift limits/home, P16 feedback, claw
polarity, and any new distance-sensor ports, mounting angles and offsets.

None of those checks or powered tests was performed in Phase 2A.

