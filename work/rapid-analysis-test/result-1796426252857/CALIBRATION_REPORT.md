# Calibration analysis

Raw SHA-256: 36bbd4ddb630fdaa1893183c613aae93f88953466c635bc548963fbf81399c2d

Captures: 4; usable: 1; issues: 5; missing guided measurements: 24.

Raw bytes are preserved in original-raw.log. Capture IDs include log session, trial and event ID. Raw details join by session, ID AND timestamp. Duplicate, undone, missing-detail and invalid readings are excluded from recommendations.

All review candidates remain UNQUALIFIED. Coordinates are local odometry observations, not surveyed field targets. Timings include human reaction and recorder scheduling; no mechanism completion sensor is inferred. Repair-affected lift heights, gaps and clearances require physical retesting. No robot configuration was written.

See relative-pairs.csv, mechanism-timings.csv, lift-angles.csv, review-candidates.csv and invalid-missing.csv. LOG_STATS evidence is preserved in analysis.json.

## Measurements (unqualified)

| name | source | p16_degrees | local_odom_x | local_odom_y | local_odom_heading |
| --- | --- | --- | --- | --- | --- |
| goal_base | 1:1:1 | 42 | 0 | 0 | 359 |

## Relative observations (inches/degrees)

None recorded.

## Human-marked timings

None recorded.

## Invalid or missing evidence

| source | name | reason |
| --- | --- | --- |
| 1:1:2 |  | duplicate capture |
|  |  | corrupted serial line |
|  |  | corrupted serial line |
| 1:1:3 |  | invalid raw sensor/motor detail |
| 1:1:4 |  | missing matching raw detail (id AND timestamp) |
|  | preload_clearance |  |
|  | preload_score_lift |  |
|  | preload_score_pose |  |
|  | goal_retreat |  |
|  | safe_lower |  |
|  | safe_turn |  |
|  | loader_collection |  |
|  | stack_extraction |  |
|  | stack_clearance |  |
|  | stack_score_lift |  |
|  | unloaded_raise_start |  |
|  | unloaded_raise_end |  |
|  | unloaded_lower_start |  |
|  | unloaded_lower_end |  |
|  | loaded_raise_start |  |
|  | loaded_raise_end |  |
|  | loaded_lower_start |  |
|  | loaded_lower_end |  |
|  | claw_open_start |  |
|  | claw_open_end |  |
|  | claw_close_start |  |
|  | claw_close_end |  |
|  | driver_lower_preset |  |
|  | distance_optional |  |
