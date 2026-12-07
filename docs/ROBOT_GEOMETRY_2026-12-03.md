# Valkyrie Robot Geometry
Historical December3 record. Current surveyed values and their qualification
status are centralized in `include/robot_geometry.hpp` and documented in
`docs/GEOMETRY_CALIBRATION_2026-12-06.md`. Old coordinates below must not override
the new R/C survey; active tracking still defaults to the existing offset pair.

Measured December 3, 2026

## Coordinate Convention
- Origin: odometry reference center
- Positive X: robot right
- Positive Y: robot forward
- Heading: clockwise from forward
- All dimensions in inches

## Chassis
- Width: 13.50
- Length: 15.50 (previous measurement)
- Track width: 11.25
- Wheelbase: 10.25
- Left edge X: -7.00
- Right edge X: +6.50
- Front edge Y: +8.75
- Rear edge Y: -6.75 (derived)
- Left protrusion: 0
- Right protrusion: 0
- Rear protrusion: 0

## Claw
- Maximum open width: 5.30
- Maximum closed width: 3.45
- Forward protrusion: 3.00
- Forward extent from origin: 11.75
- Forward protrusion applies to measured lift position only.
- Other lift positions require field verification.

## Distance Sensors
P8 Left:
- X: -4.50
- Y: +5.00
- Height: 10.50
- Heading: 270 degrees

P10 Right:
- X: +4.00
- Y: +2.75
- Height: 11.00
- Heading: 90 degrees

P9 Front:
- Reserved, not installed

Both installed sensors face horizontally outward.
Performance qualification pending.
Position corrections remain disabled.

## Current LemLib Odometry
- P7 diameter: 1.9585
- P7 offset: +1.200
- P5 diameter: 2.000
- P5 offset: +2.000
- IMU: P20
- No odometry tuning changes authorized by this survey.
