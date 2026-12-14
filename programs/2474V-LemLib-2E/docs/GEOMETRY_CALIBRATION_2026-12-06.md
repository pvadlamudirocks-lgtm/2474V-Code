# Measured geometry and lift-height integration — December 6, 2026

## Authority and configuration

The single executable source of measured geometry/calibration is `include/robot_geometry.hpp`.
Coordinates are inches; +X right, +Y forward, clockwise heading from +Y. R is the
red-dot physical survey reference. C=(4.125,1.250) relative to R is the geometric
front/rear axle midpoint, **not** a qualified effective turning center. No existing
route, starting pose, PID gain, motor port, mechanism speed or homing procedure was changed.

`VALKYRIE_TRACKING_GEOMETRY=0` remains the default: P7 +1.200, P5 +2.000.
Selection1 is an **experimental** C-based pair: P7 +0.475 RIGHT, P5 +1.000 FRONT.
Both retain effective diameters1.9585/2.000 and the existing reversal/ratio settings.
The installed LemLib0.5.6 `include/lemlib/chassis/trackingWheel.hpp` Rotation examples
explicitly define positive vertical distance to the right and horizontal distance
to the front. The source library is not modified. Physical diameter2.000 for each
wheel is recorded separately from effective diameter.

Select with the existing helper, which now includes tracking selection in its
cache signature and forces cleaning when that selection changes:

```powershell
Set-Location -LiteralPath 'C:\Users\vadla\Downloads\2474V-LemLib-2E'
# Default/fallback, existing school program; build only:
& .\tools\build_pinnacle.ps1 -Clean -Interface 2 -Calibration 0 -Alliance 0 -TrackingGeometry 0
# Experimental geometry, calibration-only program; build only:
& .\tools\build_pinnacle.ps1 -Clean -Interface 9 -Calibration 0 -Alliance 0 -TrackingGeometry 1
# Return the local binaries to default/fallback:
& .\tools\build_pinnacle.ps1 -Clean -Interface 2 -Calibration 0 -Alliance 0 -TrackingGeometry 0
```

No upload is part of this work. Interface9 still vetoes powered autonomous;
unqualified motion/distance/Optical features remain disabled. A changed tracking
selection changes the odometry model and must be physically qualified separately.
Do not use old route results as proof that the experimental model is accurate.

## Complete physical survey implemented

| Chassis quantity | Inches |
|---|---:|
| Width |13.75|
| Left / right side length |15.50 / 15.50|
| Overall longitudinal bounding extent |15.50|
| Lower / upper left C-channel X relative R |−3.00 / −2.90|
| Front-left corner R |(−3.00,9.00)|
| Front-right corner R |(10.75,9.00)|
| Rear-left corner R |(−3.00,−6.50)|
| Rear-right corner R |(10.75,−6.50)|

Correction (December 7): the operator confirmed no longitudinal stagger between the two chassis sides. The earlier right-side 9.25/6.25 entries and 15.75 bound are superseded by 9.00/6.50 and 15.50. The conservative C-centered JerryIO footprint is 14.25 × 15.50 inches. Use the **lower left
C-channel** for wall measurements. Track11.25; wheelbase10.50; drive wheels2.75;
effective wheel RPM450. Front/middle/rear left wheel centers relative R are
(−1.50,6.50),(−1.50,3.25),(−1.50,−4.00). Right X is9.75 with corresponding Y
values **assumed**, not independently measured. Axle spacings3.25/7.25; middle
axle is2.00 ahead of C.

| Tracker | R position | C position | Physical/effective diameter | Existing/candidate offset |
|---|---|---|---|---|
| P7 vertical |(4.600,−3.000)|(.475,−4.250)|2.000/1.9585|+1.200/+.475|
| P5 horizontal |(3.000,2.250)|(−1.125,1.000)|2.000/2.000|+2.000/+1.000|

P7 barely rolling during some powered CW turns remains unresolved. New geometry
alone does not establish contact, rolling accuracy, a fixed pivot or correct
absolute localization. Preserve all previous raw/passive tests; do not repeat
them indiscriminately.

## Reference, sensor and claw transforms

Body vector(x,y) at heading h transforms as:

`(x*cos(h)+y*sin(h), -x*sin(h)+y*cos(h))`.

`toCenter` / `toRedDot` translate body-frame coordinates. For world coordinates,
`centerPositionFromRedDot` and its inverse rotate the R-to-C displacement before
translation. Nonfinite pose/vector inputs are rejected. No function changes
odometry or grants motor ownership.

P8 face R=(−.650,3.500), C=(−4.775,2.250), height10.50, yaw270°, pitch0°.
Y assumes the5.50in measurement was backward from the front-left edge atY9.00.
`sensorRayFromCenter` returns the rotated sensor origin, projected beam direction
and normalized heading from an explicitly supplied C-world pose. It includes
the face offset; it never treats a sensor reading as distance from robot center.
The existing wall-correction code reuses the same rotation transform. P8 is
uncalibrated; actual and shadow automatic corrections remain disabled. Legacy
odometry is not newly certified to represent C. P9 is absent; P10 is pending the
new measurement and its former values are preserved only as historical evidence.
Do not substitute old or invented P10/front extrinsics. P8's high mounting requires
actual wall visibility, pitch/roll, confidence and obstruction checks.

Fully lowered collection: held pin R=(3.750,10.125), C=(−.375,8.875).
Inside open gap4.00, outside open width4.50; pin forward of front-left edge1.125;
closed jaw ahead of pin1.50 and beyond front-left edge2.625; open forward extension
beyond that edge2.50. `centerPositionForCollectionPin(target,heading,lift_deg=0)`
subtracts the rotated held-pin offset. It rejects nonzero lift configuration:
only forward reach was additionally reported at179.39°, not a complete elevated
X/Y profile. No full high-lift reach or interpolation was invented. Toggle
geometry and mechanism are intentionally untouched.

## Lift calibration, commands and bounds

P16 is continuous software-relative rotation in degrees, including values over360.
Fully lowered collection is the measured physical/software zero. Startup-zero
repeatability was reported checked; **automatic homing is not qualified**. The
existing single startup reference procedure remains unchanged.

| P16 degrees | Lower gripping edge in | Upper edge in | Geometric midpoint in |
|---:|---:|---:|---:|
|0.00|1.85|5.00|3.425|
|179.39|6.00|9.00|7.500|
|271.23|10.75|13.25|12.000|
|359.21|13.75|16.25|15.000|
|594.93|21.00|23.75|22.375|

`liftHeight(degrees,HeightReference)` and `liftDegrees(inches,HeightReference)`
perform piecewise linear interpolation/inversion and return `std::optional`.
No extrapolation, clamping or wrapped-360 interpretation is performed. NaN,
infinity, invalid enum and out-of-range input return empty. Exact knot values
are returned directly. Calibration coverage to594.93 is **not** loaded/mechanical
travel authorization.

New command adapters preserve existing degree-based APIs and controller behavior:

```cpp
using robot::geometry::HeightReference;
// In the existing central src/autons.cpp command authoring:
robot::auton::raiseLiftHeight(6.0, HeightReference::lower);  // 179.39 degrees
robot::auton::lowerLiftHeight(1.85, HeightReference::lower); // zero degrees
robot::pinnacle::author::liftHeight(13.25, HeightReference::upper, 4000); //271.23
// Existing serialized mechanism owner (not a new motor writer):
mechanism_controller.auton_target_height(6.0, HeightReference::lower,
    4000, robot::mechanisms::Finish::stop, now);
```

`LiftControl::target_height` and `Mechanisms::auton_target_height` delegate to
their degree-based methods. They preserve readiness, ownership, mode, feedback,
settling, timeout, hold qualification, pulse conflict and travel checks. New
height command adapters additionally retain the existing bounded native400°
ceiling; conversions above it remain valid for measurement but are rejected for
these commands. Existing legacy authored raises still have their stricter396°
validator, and the existing legacy `lowerLift` authoring supports score0 only;
height helpers do not broaden those semantics. General offline `author::liftHeight`
uses the existing Action::lift path and its checks. Invalid authoring inputs
become invalid targets rejected by existing preflight. No existing route or
qualification flag was changed and no new routine was enabled.

For held-pin planning only, from a qualified C-world frame:

```cpp
auto center = robot::geometry::centerPositionForCollectionPin({100,200},90);
// center=(91.125,199.625); desired heading remains90.
// This is a math example, not a surveyed field coordinate or an enabled route.
```

## Required physical continuation

Before using the experimental model: independently observe powered CW/CCW center
and quarter turns, P7/P5 contact, then ruler-measured forward/reverse/lateral
travel and heading/settling. Qualify lift heights under actual load and repeatable
zero; verify safe travel rather than treating the table's last row as a limit.
Measure P10 and any future P9/profile extrinsics; qualify P8 wall visibility.
High-lift pin reach, collision/swept envelope, scoring gaps, loaded overlaps and
actual field poses remain separate measurements. Manually repositioning the robot
during the measurement session explains reported IMU/odom changes; those changes
alone are not evidence of powered drivetrain movement. Professional motor/wiring
inspection and historical SDK flags are both preserved without equating the
flags alone with confirmed physical motor damage.
