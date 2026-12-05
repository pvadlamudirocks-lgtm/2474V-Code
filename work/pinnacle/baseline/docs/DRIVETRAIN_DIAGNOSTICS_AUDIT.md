# Drivetrain diagnostics and configuration audit

Date: 2026-11-26 (America/Chicago). Active workspace: `C:\Users\vadla\Downloads\2474V-LemLib-2E`.
Read-only reference: `C:\Users\vadla\Downloads\2474V Startup Recovery`.

## A. Configuration findings

| Item | EZ reference | LemLib Phase 5C4D |
|---|---|---|
| Installed dependencies | EZ-Template 3.2.2, PROS 4.1.1, LVGL 8.3.8, Okapi 5.0.0 | LemLib 0.5.6, PROS 4.2.1, liblvgl 9.2.0 |
| Signed drive ports | left -6/4, right -3/2 | left -6/4, right -3/2 |
| Software cartridge | Constructors leave the existing device setting; supplied physical logs read **1 = green/200 RPM** | Explicit **blue/600 RPM**, value 2, both construction and setup; every driver health check requires blue |
| Geometry | 2.75 inch wheel; EZ numeric CARTRIDGE=600, ratio=600/450 | 2.75 inch wheel; motor cartridge=600, wheel RPM=450, ratio=600/450 |
| Sensors | IMU P20, vertical P7, horizontal P5 | Same ports; present tracker offsets/signs preserved |

### All drivetrain construction/configuration paths

EZ `src/main.cpp:300` constructs `ez::Drive({-6,4},{-3,2},20,2.75,600,600.0/450.0)`.
The active integrated-encoder constructor in `patches/EZ-Template/drive.cpp:21` builds each motor as `pros::Motor(abs(port))`, then calls `set_reversed`. The other three drive constructor overloads in the same file also use port-only motor constructors. Their gear arguments are not forwarded to PROS. All call `drive_defaults_set`; its PID/curve/exit setup contains no motor cartridge setter. `Drive::initialize` initializes curves, calibrates IMU, and resets drive sensors; it does not select a cartridge. `drive_rpm_set` updates only EZ's CARTRIDGE variable; `drive_ratio_set` updates only its ratio. `drive_tick_per_inch` uses `(50*(3600/CARTRIDGE))*RATIO/(diameter*pi)`.

The installed PROS 4.1.1 `include/pros/motors.hpp:74` defaults gearset and units to **invalid**, despite a nearby stale documentation comment mentioning green. PROS's tagged C++ constructor skips configuration when the argument is invalid. Therefore the source does **not** demonstrate an EZ initialization that changes blue to green. It demonstrates an omission: the requested numeric 600-RPM conversion value never configures the motors. The supplied green readbacks establish the live result; device history/defaults are not recoverable from this audit.

No explicit `set_gearing`/`motor_set_gearing` drive override was found in the original application or EZ patch sources. The installed `firmware/EZ-Template.a` has no undefined references matching those setters (`arm-none-eabi-nm -u -C`). Mechanism constructors use green at P13/14/15/17/19, not the drivetrain. A misleadingly named `p6_check` uses `TOGGLE_OTHER_PORT=0`, and its path is bypassed by `TOGGLE_SINGLE_MOTOR_TEST=true`; it does not construct a motor on drivetrain P6 in this configuration. Flex ports are P11/12. No reference code was changed.

LemLib's live `Runtime` in `src/commissioning_runtime.cpp` constructs left and right `MotorGroup`s with `robot_config::drive::cartridge` (blue). `setup` explicitly calls `left/right.set_gearing_all(blue)`, sets rotations, and selects BRAKE. `group_ok` checks every signed port, blue readback, rotations, and finite feedback on every tick. The separate, inaccessible Phase 2A `NativeChassisConfiguration` in `src/chassis.cpp` also constructs both groups with blue. The driver/integration adapters accept existing groups rather than constructing new ones; they validate blue and do not override gearing. The new observer uses C telemetry getters only and constructs no motor handles.

Both installed `include/pros/abstract_motor.hpp` and `include/pros/motors.h` define red=0/100 RPM, green=1/200 RPM, blue=2/600 RPM. Cartridge configuration was **not changed** by this task.

### Feedback, voltage, and speed implications

PROS returns motor RPM and converted position through the VEX SDK. Configured gearing is the SDK's cartridge assumption for shaft RPM and rotation/degree conversion; it cannot detect the physical cartridge. A green software setting with a physical blue cartridge is consistent with roughly one-third of true shaft RPM. Multiplying such a readback by 0.75 wheel/motor ratio preserves that scale error. This is an explanation to test against logs, not a measured correction certified by this software audit.

The old observer's `encoder_ips_est` is **RPM-derived**, not a finite difference of its logged raw counts: mean signed RPM * (450/600) * 2.75*pi/60. Raw counts are separately logged from positive physical ports. The new observer reports that same RPM estimate, an explicitly labelled `rpm*600/configured_nominal_rpm` physical-blue hypothesis, and a raw-count delta estimate assuming 300 counts per physical blue output revolution. It does not use any of these diagnostics to control the robot. Tares, wraparound, wheel slip, sequential read skew, and the assumed counts scale can invalidate comparisons; compare steady straight motion, not aggressive turning, and inspect validity/timestamps.

PROS `motor_move_voltage` forwards signed millivolts to `vexDeviceMotorVoltageSet`; there is no gear multiplier in that command path. Changing the configured gear therefore does not directly multiply an arcade voltage request. This does **not** imply equivalent complete driving behavior: velocity/position control, active-brake feedback conversion, motor firmware protections and current limiting can matter. Heading hold uses IMU-derived heading; no gains or correction limits changed here.

LemLib's tracking-wheel motor fallback uses rotations and selected motor gearing in distance conversion. This project explicitly creates the right-side fallback, sets rotations on both groups, and resets tracking wheels during setup. Its blue setting and 450 wheel RPM are consistent. Existing active-brake normalization assumes blue/300 counts per revolution; it is not retuned to match the old live green configuration. Sensor reset/rebase rules remain unchanged.

`faults=2` is `E_MOTOR_FAULT_DRIVER_FAULT` (driver/H-bridge) in the installed headers. Flag bit 64 is not defined: installed flag masks are 1, 2, and 4 only. The observer retains raw values and does not reinterpret bit 64, clear faults, or add a new motor shutdown policy. Physical operation alone does not establish why that fault bit is present.

Primary upstream sources supporting the PROS wrapper behavior:
- https://github.com/purduesigbots/pros/blob/4.1.1/src/devices/vdml_motors.cpp
- https://github.com/purduesigbots/pros/blob/4.2.1/src/devices/vdml_motors.c
- https://pros.cs.purdue.edu/v5/pros-4/group__c-motors.html
Installed headers/source and the user's live observations take priority over generic examples.

## B. Observer design and record schema

`src/drive_diagnostics.cpp` is a read-only task at one priority below the normal runtime. It starts after successful setup. Fast sampling targets 200 ms; motor temperature/units/brake and battery health target 1000 ms. If output blocks, only this observer waits; it skips catch-up bursts and reports missed intervals. No serial-mode settings, upload behavior, dependency, or device configurations are changed.

The driver publishes a fixed-size frame at tick exit, including early/fault exits. Every payload word is a lock-free atomic with a sequence counter. Readers attempt once and reject inconsistent frames; neither side spins or allocates. Motor-write observations occur under the **existing** output lock, after the unchanged group voltage calls, and preserve errno. These hooks add bounded CPU work, not formatting, waits, device reads or new locks. Normal driver and repeated fault printf/fflush blocks were removed from the active loop; setup messages remain before driving.

Records begin `LL_DRIVE type=... seq=... ms=... part=...`. Each transmitted fragment is at most 191 bytes including newline, excluding the local NUL. The formatter reuses the corrected EZ observer's whole-token fragmentation and metadata repetition. Logical records use a 2048-byte buffer; invalid ASCII, oversized records/tokens and format errors are rejected rather than truncated. Counters track format and output errors. `nan` denotes invalid numeric hardware readings; each getter also has an errno slot. Hardware reads are sequential, not simultaneous.

| Type | Contents |
|---|---|
| CONFIG | Protocol, intervals, ports, physical-blue/count assumptions, heading-hold flag and command interpretation |
| INPUT | Raw LY/RX; deadzoned forward and clamped/truncated 1.30 turn; arcade mixed commands; actual policy voltage before hold; after-hold voltage; final request after recovery; active/coast/fault/stage |
| CONTROL | Heading hold enabled/engaged, target/error/rate/correction; anti-tip validity, pitch/roll/rates, recovery state/ownership/proposed command/arm state |
| MOTOR | Per-motor signed port; latest group request, write result/errno and age; successful software command or nan; electrical sign; reported mV/RPM/current; physical-positive raw counts/time; torque/power/faults/flags/gearing |
| HEALTH | Per-motor temperature, gear, encoder-unit and brake-mode readbacks |
| PERF | Driver work duration (before frame publication), period, frame-publication overhead/max, observer elapsed/prior full report time, missed intervals/errors, all speed estimates, pose/heading/validity |
| BATTERY | Voltage/current/capacity/temperature and errors |

Frame `valid_mask`: bit 0 = pose reached and valid; bit 1 = validated joystick inputs; bit 2 = final command calculation reached. `coherent` and `fresh` (age <=100ms) must also be checked before interpreting frame fields. Fields not reached are placeholders, not evidence of an applied zero. Command mailbox timestamps are independent of frame timestamps and cover watchdog zero calls as well as ordinary drive writes. A successful group return is **not** an individual motor acknowledgment or proof of applied physical voltage; compare reported voltage and per-motor faults. Failed attempts are nan for `applied_software_mv`, without guessing the last physical state. `odom_ips` is unsigned translation magnitude; motor estimates are signed center speed.

## C. Heading-hold comparison

`include/drive_diagnostics_config.hpp` defines `VALKYRIE_HEADING_HOLD=1` unless overridden. The existing `HeadingHold::enabled` now refers to this flag. With 0, its existing early-return resets the heading controller and returns the input DriveOutput unchanged. Arcade math, manual turns, active braking, coast, anti-tip/recovery, mechanisms, output interlock, watchdog and autonomous restrictions continue on their existing paths. No heading gains, release thresholds, caps, or saturation algorithms changed.

For normal PROS builds: clean first, then `pros make EXTRA_CXXFLAGS=-DVALKYRIE_HEADING_HOLD=0`; use 1 for the enabled comparison. A clean build is necessary because build flags are not tracked as source dependencies. The default remains enabled. Do not mix hot and cold binaries from different builds.

## Backup and rollback

Before any code changes, all 757 preexisting files and 163 directories were archived in:
`backups/phase5c4d-20261126-211349/complete-project.zip`.
Every archived file was SHA-256 verified against `manifest.json`. The original project's 15,772-file pre-work SHA-256 inventory, including Git metadata, is `reference-before.json` beside it.

For complete rollback, stop development/build processes, extract the archive to a fresh recovery directory, validate it against manifest.json, and use that recovered project in place of the modified workspace. This also restores original bin/.d outputs. Keep the current workspace and backup until recovery is verified. Do not overlay blindly: an overlay would leave the added diagnostic source file active. A source-only rollback requires restoring the two modified original files (`src/commissioning_runtime.cpp`, `include/driver_heading_hold.hpp`) and removing the new diagnostic `.cpp` from `src`; the complete fresh-directory method is preferred. No rollback step touches the EZ reference.

## Validation

Final results and preservation verification are recorded below after execution. No hardware qualification is claimed. Later USB tests should verify header flag value, gear readbacks=2, output signs, neutral/coast/active braking, A stop, disable/autonomous inhibition, existing Y recovery and all mechanism controls, observer disconnect behavior, 200/1000 ms cadence, loop/observer overhead and watchdog margin. Compare enabled/disabled runs under the same battery/load and cartridge configuration before attributing a speed/turn difference to heading hold.
