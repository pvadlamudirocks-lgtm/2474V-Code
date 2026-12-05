# Transmission correction — 2026-11-26

Current rates: fast 200 ms; slow 1000 ms. The existing background display/logging task
is the sole EZ_DRIVE writer. Driver callbacks remain atomic publishers with no IO.
All original measurement fields remain. Every fragment repeats type, seq and ms;
MOTOR/HEALTH also repeat port. part starts at 1 for each logical record. Reassemble
by sample/type/port/part; CONFIG defines the session. All slow records use the same
sample timestamp as the fast records (not a claim of simultaneous device reads).

Formatter: 2048-byte checked vsnprintf buffer; 192-byte fragment buffer, including
newline and NUL; maximum transmitted length 191 bytes. NUL is not transmitted.
Complete ASCII tokens only; non-ASCII, oversized formatting or oversized tokens are
rejected before any fragment is emitted for that logical record. format_errors and
io_errors appear in PERF. Firmware compiler checks all printf argument types.
Model tests exercise all schemas, NaN and max uint32 IDs; these are not execution of
the embedded formatter or physical transport tests. Review establishes bounds, and
PROS compilation checks the actual formatter. No new task, motor writer, waits in
callbacks, serial mode changes, global stdout buffering changes or kernel patch.

Confirmed transport behavior: PROS CLI 3.5.6 raises the reported warning from its
COBS decoder before text decoding. It is not evidence of Unicode trouble. PROS
4.1.1 serial writes are mutex-serialized; ordinary concurrent prints should not
interleave inside a COBS frame. The serial queue is 2047 bytes and has downstream
loss paths. Source inspection cannot establish that a particular loss path occurred.
Long ASCII records alone are not invalid COBS. Queue/USB/bridge loss or another
framing failure remains suspected, not proven. Newlib may split/coalesce writes;
191-byte application lines are NOT a guarantee of 191-byte wire packets.

Primary sources:
- https://github.com/purduesigbots/pros-cli/blob/3.5.6/pros/serial/devices/vex/v5_user_device.py
- https://github.com/purduesigbots/pros/blob/4.1.1/src/system/dev/ser_driver.c

Bandwidth model (not measured): fixed representative 100000 IDs, -600.125 numeric
readbacks, four motor records/sample and four health records/second. Before:
2322 bytes/fast sample * 10 + 734 bytes/second slow = 23954 bytes/second.
After: 3139 bytes/fast sample * 5 + 769 bytes/second slow = 16464 bytes/second,
about 31% less. Maximum modeled old line 565 bytes; new 188 bytes (hard cap 191).
Excludes COBS/stream framing, one-time CONFIG and other startup/fault messages.
Actual values, scheduling and errors alter traffic. Command/pose speed measurements
retain their original meaning. Important existing fault/startup writers remain;
quiet mode still suppresses repetitive healthy/unconfigured chatter. Shared stdout
and device access can contend; no hard real-time or zero-blocking claim is made for
existing fault print paths. The new periodic logger never makes the driver wait on
its own lock or task. Sampling/report timing counters remain available.

Rollback THIS correction only: backup folder
C:\Users\vadla\Downloads\2474V Startup Recovery\_backup_drive_transport_20261126
Restore drive_diagnostics.cpp to src/, drive_diagnostics.hpp to include/, and
EZ_DRIVE_DIAGNOSTICS.md to docs/, then rebuild. Remove or retain the new offline
tests/drive_transport_test.cjs as desired. Do not reset unrelated working changes.
No upload or hardware test was performed. Capture a new terminal log and inspect
COBS warnings, parts, sequence gaps, io_errors, format_errors and loop_period_ms
before treating transmission as qualified.

---

# EZ drivetrain diagnostic logging

Enabled in `include/drive_diagnostics.hpp`: `enabled=true`, `quiet_periodic=true`.
Set `enabled=false` and rebuild to disable capture and quiet suppression together.
Set only `quiet_periodic=false` to restore the existing repetitive diagnostic prints.
No new task or controller writer is created. The existing lowest-priority display task
samples outside its screen mutex. Driver/motor callbacks publish lock-free atomics only;
they never wait for the sampler or print. This does not prove zero timing impact:
device access and stdout share system resources. Physical timing/transport validation
is still required. No motors have been run as part of this implementation.

## Records and units

ASCII, space-separated key=value records with prefix `EZ_DRIVE`. Join records using
`session` (CONFIG/INPUT) and `seq`; a new CONFIG starts a new sequence. Six logical records per
fast sample: INPUT, four MOTOR, PERF. Each is split into bounded fragments. Target interval 200 ms; actual interval includes
existing display-task scheduling and report time. Five additional records approximately
every 1000 ms: four HEALTH and BATTERY. STATE reports observed driver exit.

- CONFIG: expected signed ports -6/4/-3/2; wheel diameter 2.75 in is explicitly tracked
  configuration, NOT a live readback. Gear ratio and cartridge RPM come from EZ getters.
- INPUT: raw LY/RX (-127..127), processed forward and amplified turn, pre-EZ mixed
  outputs (-127..127). L_req_mv/R_req_mv are latest per-side voltage requests AFTER
  existing EZ joystick/braking and safety logic, only when both motor requests agree.
  These fields are not measured output. coast=1 is the driver's coast selection;
  HEALTH brake_enum is the hardware API brake-mode readback. Loop body excludes the
  existing 10 ms sleep; loop period includes sleep/scheduling. Raw joystick API errno
  was not captured by the existing control code; input_valid checks range/coherence.
- MOTOR: one each for physical P6/P4/P3/P2. req_mv is logical motor API request;
  req_electrical_mv applies the configured reversal for interpretation, NOT measured
  voltage. write_result/errno report the original API call. A failed write does not
  establish that this request was applied. cmd_ms/age show freshness. PTO-skipped or
  startup-inhibited writes are not fabricated. reported_mv is motor API readback.
  RPM uses the existing reversed Motor handle; PROS normalizes movement telemetry.
  Do not negate RPM again. Encoder is positive-port raw counts, NOT normalized degrees;
  reversed motors may have opposite raw encoder signs. Current mA, power W, torque Nm.
  err order: connection/RPM/voltage/current/encoder/power/torque/faults/flags/overtemp.
- PERF: side means and first-minus-second side RPM differences; mean shaft RPM;
  wheel_rpm_est=mean_rpm/live_ratio; encoder_ips_est=wheel_rpm_est*pi*2.75/60.
  This signed wheel estimate assumes nominal diameter, gearing and no slip.
  odom_ips is nonnegative public XY displacement/time from P5/P7/IMU odometry.
  yaw_dps uses consecutive unwrapped IMU rotation readings. Values are asynchronous,
  not a simultaneous sensor acquisition. Derivatives are NaN after invalid readings
  or gaps over 1000 ms. Pose units inches/degrees; tracker raw values centidegrees;
  P16 uses the existing corrected mechanism-degree conversion without updating or
  resetting lift state. output_fault/nav_fault_history/lift_mode are software states.
  err order: IMU heading/rotation/status/P5/P7/P16/battery voltage/current.
  read_span_ms covers fast reads; prev_report_ms covers the previous entire sampler
  invocation (including slow reads and terminal writes). missed_intervals counts
  whole skipped 200 ms periods per gap; it is not proof of serial delivery.
- HEALTH: temperature C, gear enum (0=100,1=200,2=600 RPM), brake enum
  (0=coast,1=brake,2=hold), current limit mA, voltage limit mV, matching error list.
- BATTERY: capacity percent and temperature C. Voltage mV/current mA are in PERF.

Invalid numeric readbacks are `nan`, never silently zero. Zero errno alone does not
prove validity; finite/sentinel checks also apply. config_ok verifies signed handles;
pose_ok includes tracker/IMU validity. Existing fault latches are reported, not cleared.
observer_drops counts nonblocking observer contention/unknown ports. io_errors counts
negative print returns, NOT end-to-end delivery. Sequence gaps/partial lines can reveal
transport loss. PROS CLI framing errors are not diagnosed by this logger. Hardware
and communication testing are required before relying on measurement accuracy.

Quiet mode suppresses healthy/unconfigured claw-distance chatter and healthy periodic
mechanism summaries. Sampling, automatic-clamp state, startup and fault messages remain.
There can still be concurrent important event/fault prints from the existing program.

## Backup and rollback

Pre-edit backup: `C:\Users\vadla\Downloads\2474V-EZ-drive-diagnostics-backup-2026-11-26`.
`project/` contains exact pre-edit files; `manifest.json` contains SHA-256 hashes;
`history.bundle` preserves Git refs. Original uncommitted work is in the file snapshot.

To undo just this task, first save any subsequent edits. Restore these six files from
matching paths under backup `project/`: `src/main.cpp`, `src/subsystems.cpp`,
`src/claw_distance.cpp`, `include/EZ-Template/navigation_hooks.hpp`,
`patches/EZ-Template/drive.cpp`, `firmware/EZ-Template.a`.
Move the new `src/drive_diagnostics.cpp` and `include/drive_diagnostics.hpp` outside
PROS source/include discovery (or remove them after confirming the backup). The new
`docs/EZ_DRIVE_DIAGNOSTICS.md` and `tests/drive_diagnostics_contract_test.cjs` are optional.
Run `pros make clean` then `pros make`. Do not reset the repository: unrelated
pre-existing modifications must remain preserved.

## Build, upload and capture (operator actions only)

PowerShell, with PROS on PATH:

```powershell
Set-Location 'C:\Users\vadla\Downloads\2474V Startup Recovery'
pros make
pros upload --slot 1 --after none
pros terminal --output "$env:USERPROFILE\Downloads\EZ-drive-diagnostic.log"
```

Slot 1 is the project's current configured slot. Confirm it is the intended slot before
upload; substitute another approved slot if needed. No upload has been performed.
Run normal driver control; logging arms automatically in opcontrol, not autonomous.
Keep existing autonomous selection/routines unchanged. Stop terminal with Ctrl+C.
Full CLI path if needed:
`C:\Users\vadla\AppData\Roaming\Code\User\globalStorage\sigbots.pros\install\pros-cli-windows\pros.exe`.
The logger does not diagnose the cause of slowdown by itself. Compare requested mV,
reported mV, normalized RPM, same-side differences, temperature, current, battery,
input/mode and actual sample timing before drawing conclusions about loading or control.
