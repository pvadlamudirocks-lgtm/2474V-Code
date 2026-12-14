# Phase 2B preparation: exact driver-control audit and proposal

Scope: documentation only. No Phase 2B runtime implementation or hardware operation.
Phase 2A is accepted as a non-actuating software foundation. The user reports a
successful clean build/link in the VS Code PROS Integrated Terminal; that does
not constitute physical robot qualification.

## 1. Frozen-reference equivalence

Read-only GitHub retrieval confirmed branch ez-template-final-checkpoint-2026-11-25
points to bf8f7984f09448589ccc67e9e4d6c59a2722ae6d. Compared actual local file bytes
using Git blob hashes against that commit's recursive, non-truncated tree.
Of 114 selected files, 74 match exactly and 40 match after ONLY CRLF-to-LF
normalization. None is missing or substantively different. An inverse inventory
check found no additional active .cpp/.c/.cc/.hpp/.h/.cjs files in the audited
src, project include, patches and tests directories.

This covers all project src, project/EZ headers (excluding PROS, Okapi and LVGL
vendor headers), patches, tests, Makefile, common.mk, project.pros and EZ-Template.a.
It is not a byte-equivalence claim for the whole repository, backups or all vendor
libraries. Relevant driver, mechanism, safety and calibration contents match.
Different local HEAD values therefore do not imply source differences here.

See PHASE_2B_SOURCE_EQUIVALENCE.md for the complete comparison manifest.
The installed EZ archive is byte-identical to the frozen archive:
Git blob 13acae14d3f50684313788a6160ddae9d6d058a5;
SHA-256 36E4285B91B157991A37298D32BCFB276FB44F825B71FE1900DBB140AA7869FB.

## 2. Exact arcade call chain

Evidence: frozen [main.cpp](https://github.com/pvadlamudirocks-lgtm/2474V-Code/blob/bf8f7984f09448589ccc67e9e4d6c59a2722ae6d/src/main.cpp#L109),
[driver loop](https://github.com/pvadlamudirocks-lgtm/2474V-Code/blob/bf8f7984f09448589ccc67e9e4d6c59a2722ae6d/src/main.cpp#L575),
[tagged user_input.cpp](https://github.com/EZ-Robotics/EZ-Template/blob/v3.2.2/src/EZ-Template/drive/user_input.cpp),
and frozen [patched drive.cpp](https://github.com/pvadlamudirocks-lgtm/2474V-Code/blob/bf8f7984f09448589ccc67e9e4d6c59a2722ae6d/patches/EZ-Template/drive.cpp#L229).

The controller reads left Y as Y and right X as X. It calls
driver_arcade_control(Y, -X). Inside, deadzone is applied separately to Y and -X:
values in the inclusive interval [-5, 5] become zero; values outside are unchanged,
not rescaled. The helper negates the turn input again. Therefore positive right-X
produces positive left-side and negative right-side turn contributions.

Define D(v)=0 when -5 <= v <= 5, otherwise v.
Define C(v)=127 above 127, -127 below -127, otherwise integer truncation toward zero.
For valid integer joystick inputs [-127,127], the exact mixing order is:

~~~text
F = D(Y)
T = C(-D(-X) * 1.30)     # double multiplication, clamp, THEN truncate
L = C(F + T)             # independently clamp each mixed side
R = C(F - T)
~~~

This is not vector normalization. Saturating turn BEFORE mixing matters:
Y=127, X=127 produces (127,0), not (127,-38).
C++ static_cast<int> truncates both signs toward zero; it does not round to nearest.
For example X=+6 produces T=+7, while X=-6 produces T=-7.

The custom mixer calls opcontrol_joystick_threshold_iterate directly. It does NOT
call EZ's standard arcade helper, clipped_joystick, curve functions, curve-button
iteration or opcontrol_drive_sensors_reset. Curves are explicitly set to zero and
curve buttons disabled, but more fundamentally those curve functions are bypassed.
EZ's separate JOYSTICK_THRESHOLD (strict less-than clipping) is not consulted on
this path. There is no second deadzone on mixed outputs: (13,-1) survives.

Source header defaults and no overriding calls in audited application/patch sources:
arcade_vector_scaling=false, opcontrol_speed_max=127, practice_mode_is_on=false,
is_reversed=false. Thus nonzero mixed inputs pass unchanged through that stage.
An undocumented runtime change to those settings would invalidate this assumption.

drive_set converts double outputs to integers (truncation), sets EZ motion mode
DISABLE with no reset, and invokes private_drive_set. The patched writer clamps
each integer to [-127,127], applies its output-fault rules, and skips nonzero
writes during the first 1500 ms of uptime. Explicit zero stops remain permitted.
PTO-listed motors are skipped; no application PTO assignment was found.
For each normal motor it calls move_voltage(trunc(side * (12000.0 / 127.0))).
There is a second integer truncation at the millivolt API boundary.

Logical L goes to signed handles {-6,4}; R goes to {-3,2}. At the physical port
command boundary the configured signs are P6=-L, P4=+L, P3=-R, P2=+R (and likewise
for millivolts). Actual robot motion remains a physical verification item.

The loop ends with pros::delay(10), after mechanism, recording and telemetry work.
Its period is execution time PLUS at least the requested 10 ms delay, not a fixed
100 Hz deadline. No delta-time scaling occurs in the active-brake P calculation.

### Representative joystick cases

These are calculated software expectations, not executed motor tests.
Assumptions: valid readings, ordinary driver mode, uptime >=1500 ms, no blocking
fault/PTO/device error. H_L/H_R are state-dependent hold outputs, defined below.
For a freshly rebased stationary robot they are zero; neutral sticks do not
generally imply zero motor output.

| Left Y | Right X | Turn T | Mixed L,R | Final logical L,R | Requested mV L,R |
|---:|---:|---:|---|---|---|
| 0 | 0 | 0 | 0, 0 | H_L, H_R | State-dependent |
| 5 | -5 | 0 | 0, 0 | H_L, H_R | State-dependent |
| 6 | 0 | 0 | 6, 6 | 6, 6 | 566, 566 |
| -6 | 0 | 0 | -6, -6 | -6, -6 | -566, -566 |
| 0 | 6 | 7 | 7, -7 | 7, -7 | 661, -661 |
| 0 | -6 | -7 | -7, 7 | -7, 7 | -661, 661 |
| 50 | 10 | 13 | 63, 37 | 63, 37 | 5952, 3496 |
| 50 | -10 | -13 | 37, 63 | 37, 63 | 3496, 5952 |
| 13 | 10 | 13 | 26, 0 | 26, 0 | 2456, 0 |
| -13 | 10 | 13 | 0, -26 | 0, -26 | 0, -2456 |
| 127 | 127 | 127 | 127, 0 | 127, 0 | 12000, 0 |
| -127 | -127 | -127 | -127, 0 | -127, 0 | -12000, 0 |
| 127 | 97 | 126 | 127, 1 | 127, 1 | 12000, 94 |
| 127 | 98 | 127 | 127, 0 | 127, 0 | 12000, 0 |
| 6 | 6 | 7 | 13, -1 | 13, -1 | 1228, -94 |
| 5 | 6 | 7 | 7, -7 | 7, -7 | 661, -661 |
| 0 | 127 | 127 | 127, -127 | 127, -127 | 12000, -12000 |

## 3. Exact active-braking algorithm

### Evidence and confidence boundary

Installed metadata says EZ-Template 3.2.2 / original PROS kernel 4.1.1.
The archive contains user_input.cpp.o, drive.cpp.o and PID.cpp.o; its full bytes
match the frozen checkpoint. Read-only arm-none-eabi-objdump disassembly and
relocations were inspected for the threshold iterator, gain setter, target setter,
both raw sensor readers, left converted reader, tick conversion, final motor
writer and PID raw_compute. The branches/calls support the algorithm below.

Tagged upstream user_input.cpp has blob bd4e9e6e87b626d25605ae4996efff358aacca94.
Local patched drive.cpp and PID.cpp are authoritative for their replacements;
the original Makefile inserts those objects into the archive. Do not describe
this archive as an unmodified upstream 3.2.2 archive.

Key machine-code checks in user_input.cpp.o:
- threshold_iterate begins with OR of the two integer inputs; branch at +0x1c
  reaches PID computation only when both are zero.
- +0x2c checks left PID constants; +0x3c calls the shared target setter.
- +0x120/+0x13c read left/right feedback; +0x130/+0x150 compute their PIDs.
- +0x104/+0x10c convert outputs to integers; +0x11c calls drive_set.
- activebrake_set calls constants_set twice and tail-calls the target setter
  at +0x6c. That setter reads BOTH feedback values and calls target_set twice.
- Raw reader disassembly selects the first motor pointer and converts its
  floating position to an integer; it does not average motors.

This establishes inspected software paths in the checkpoint archive, not the
identity of a previously uploaded Brain binary or a formal proof of every
archive function. Live motor unit configuration and actual motion were not read.

### Feedback units and aggregation

Only a left vertical tracker is attached. EZ switches is_tracker to ODOM_TRACKER
only when BOTH left and right vertical trackers are enabled. Therefore this
robot's active braking remains DRIVE_INTEGRATED; P7/P5 do not replace brake feedback.

Each side reads its FIRST motor: signed P6 left and signed P3 right.
drive_sensor_*_raw returns int(get_position()), truncating before conversion.
The nominal conversion is:

~~~text
counts_per_wheel_rev = 50 * (3600 / 600) * (600 / 450) = 400
ticks_per_inch = 400 / (2.75 * pi) = 46.29961980855138
feedback = trunc(first_motor.get_position()) / ticks_per_inch
~~~

This is intended count-based distance in inches. It is only physical inches if
get_position is configured in compatible counts. The patched motor constructors
use omitted/default gearset and encoder-unit arguments. The installed PROS header
defaults both to invalid, and [PROS 4.1.1 Motor constructor](
https://github.com/purduesigbots/pros/blob/4.1.1/src/devices/vdml_motors.cpp)
skips configuration for invalid arguments. No explicit unit setter was found in
the audited application/patch sources or among direct setter references in EZ's
archive. The numeric 600 argument configures EZ's conversion math; it is not an
explicit PROS gearset write in these constructors.

Accordingly: the exact read/conversion algorithm is established, but the robot's
live selected units and software gearset are NOT established by this audit.
Do not quietly claim measured count units or measured inch-scale braking parity.
A later authorized passive capture must read units/gearing/reversal and compare
signed get_position and raw-count deltas on P6/P3.

### Initialization, updates and release

PID construction zeros target/state and gains. initialize sets brake kP=3.0
(ki=kd=start_i=0), which sets BOTH targets to current feedback. Subsequent
drive_sensor_reset sets both targets to zero and tares the first motors; the
driver-entry setter later rebases again, without taring.

On EVERY iterator call:
1. If L!=0 OR R!=0, and left PID constants are enabled, refresh BOTH targets
   from current feedback BEFORE output selection. With ordinary settings,
   send the requested L/R pair.
2. Only if L==0 AND R==0, compute BOTH PID hold outputs; targets are not refreshed.
   Thus the held position is the sample on the last nonzero command iteration,
   not necessarily the first neutral-loop position.
3. If one side is zero but the other is nonzero, the zero side receives zero
   voltage; it does NOT run its position-hold PID. Both targets still refresh.
4. With kP=0 and other gains zero, moving-stick iterations no longer rebase;
   the setter itself still rebases once. Neutral outputs compute to zero
   for finite feedback/state.

The setter only changes gains/targets; it does not reset all PID history or tare
encoders. For the current P-only configuration that history does not change the
finite-value output. Do not generalize that statement to future I/D gains.

### Calculation and limits

Frozen [PID.cpp](https://github.com/pvadlamudirocks-lgtm/2474V-Code/blob/bf8f7984f09448589ccc67e9e4d6c59a2722ae6d/patches/EZ-Template/PID.cpp#L66):
error=target-current; derivative=current-previous_current; integral updates only
when ki!=0 and inside start_i, with optional sign-cross reset. Output is
kp*error + ki*integral - kd*derivative, with no time normalization.
Current configuration reduces to 3.0*(target-feedback).

Upstream iterator optionally vector-scales above 127, then multiplies by
maxSpeed/127 and applies an upper-only maxSpeed cap. Here vector scaling is OFF
and maxSpeed=127. drive_set's integer conversion precedes the patched final
symmetric [-127,127] clamp. For finite, representable values the effective hold is:

~~~text
H_side = clamp_int(trunc(min(3.0 * (target - feedback), 127.0)), -127, 127)
mV_side = trunc(H_side * (12000.0 / 127.0))
~~~

Small errors with |3*error|<1 produce zero after truncation. At exactly one-third
nominal inch, floating representation/quantization matters; do not add a separate
invented brake deadband. Very large negative, invalid or nonfinite feedback can
reach double-to-int conversion before the downstream clamp: the iterator does
not itself provide a complete finite/range guard. A future module must explicitly
reject such input; that is a deliberate safety correction, not blind parity.

Representative finite hold cases (both mixed inputs zero):

| Error L,R in feedback units | Logical output L,R | Requested mV L,R |
|---|---|---|
| 0,0 | 0,0 | 0,0 |
| +0.25,-0.25 | 0,0 | 0,0 |
| +0.5,-0.5 | +1,-1 | +94,-94 |
| +1,-2 | +3,-6 | +283,-566 |
| +50,-50 | +127,-127 | +12000,-12000 |

### Entry, coast and competition transitions

Driver entry: auton::lifecycle_stop calls nav_cancel_sequence, which removes
callbacks, stops the drivetrain under navigation locking and stops mechanisms.
Only after cleanup does driver_control_ready authorize driver recovery from the
latched fault policy. Then BRAKE mode is selected and activebrake_set(3.0) rebases
both targets; encoders and odometry are not tared. driver_coast_mode becomes false.

D-pad UP is edge-triggered and one-way during that driver session: if not already
coasting, set the latch, activebrake_set(0.0) (including one rebase), then COAST.
A second UP press does not toggle braking back on. Stick commands still drive.
restore_driver_brakes only acts if the coast latch is true: restore kP=3.0,
rebase, select BRAKE and clear the latch. Entry always explicitly selects BRAKE
and rebases regardless of the prior latch. HOLD mode is not this algorithm.

disabled invokes autonomous_emergency_stop, lifecycle_stop, brake restoration
and the selector. Autonomous entry explicitly stops the drivetrain, begins
autonomous ownership, stops mechanisms and restores brakes. The driver's own
mode-change branch stops mechanisms, restores brakes and returns; that branch
does not itself issue a drivetrain zero, so correctness also relies on competition
callbacks/PROS behavior and existing navigation shutdown. Do not transplant that
branch in isolation. Native task cancellation/late writes require a new ownership
contract rather than reliance on callback timing.

## 4. LemLib 0.5.6 calibration and encoder compatibility

Sources: [Chassis implementation](https://github.com/LemLib/LemLib/blob/v0.5.6/src/lemlib/chassis/chassis.cpp),
[TrackingWheel implementation](https://github.com/LemLib/LemLib/blob/v0.5.6/src/lemlib/chassis/trackingWheel.cpp),
[odometry](https://github.com/LemLib/LemLib/blob/v0.5.6/src/lemlib/chassis/odom.cpp).

The planned sensor layout has vertical1=P7 and vertical2=nullptr. calibrate
therefore creates a RIGHT drivetrain substitute wheel at +trackWidth/2.
Its constructor sets ALL right motor encoder units to ROTATIONS; reset tares all
right motor positions. Physical P7 and P5 are also reset. No left motor substitute
is created for this layout, so calibrate does not similarly set/tare the left
drive group. Repeated calibration resets the existing substitute again.

Consequences:
- Naively reusing EZ int(get_position())/46.2996 after calibration yields whole
  motor-revolution quantization on the right and potentially different left units.
- One blue output-shaft revolution means 6.4795348480 nominal inches here; it is
  not one encoder count. Legacy assumed 300 counts per blue output revolution.
- LemLib's substitute averages all motors in its group, while legacy braking
  uses one motor per side. Do not use the substitute's averaged distance for
  exact-parity brake feedback.
- Changing right encoder units back to counts behind LemLib's back corrupts
  its expected rotation-based odometry conversion.
- A tare changes the feedback origin. Any old brake target becomes invalid;
  calibration must occur without an output owner, and targets must be rebased
  afterwards and again at driver entry. Pose reset alone is not a motor tare.
- Prefer an explicit feedback adapter with known units, signed first-motor
  selection, origin/epoch tracking and validity checks. A rotation-based adapter
  can recreate count quantization as trunc(300*rotations)/ticks_per_inch ONLY
  after the old count assumption is physically confirmed. A get_raw_position
  adapter is another candidate, but raw API sign/offset/tare behavior must be
  verified; do not assume it is automatically equivalent.

IMU calibration returns no success boolean. The tagged code retries up to five
times, can null its internal IMU pointer, then continues with tracking-wheel/motor
fallback, starts odometry and gives the completion rumble. Neither function
return nor rumble certifies a valid IMU. It also lacks an application-level finite
deadline for a device stuck calibrating. Explicit status/error/freshness checks
and a calibration deadline belong in later qualification. With only one physical
vertical tracker, fallback changes heading estimation to mixed tracker/drive
feedback; do not silently permit autonomous navigation on it. The original source
instead disables odometry on failed IMU calibration while still permitting the
driver path; this distinction should remain explicit in the new policy.

### Asynchronous cancellation and ownership

cancelMotion/cancelAllMotions set flags and delay 10 ms; they do not join a task.
isInMotion can become false immediately after that flag write, before the old
worker has finished and issued its final zero. waitUntilDone observes distTraveled,
not an application ownership acknowledgement for every queued/requesting task.
A late zero or motion write can interfere with newly enabled driver control.

Propose one serialized navigation dispatcher owning a controlled worker that
invokes native synchronous calls (async=false). From the application's perspective
it is still asynchronous. Stop accepting submissions, cancel queued/active motion,
wait for the controlled worker's explicit completion acknowledgement, command
zero, verify feedback epoch, then grant the driver lease and rebase. If the bounded
handoff fails, keep driver output inhibited and report the fault. Do not terminate
a task while it may hold LemLib's motion mutex, or treat a fixed 10 ms delay as
proof of quiescence. This design leaves native navigation algorithms unchanged.

## 5. Proposed Phase 2B module (not implemented)

A small driver_control.hpp/.cpp module with:
- Pure arcade_mix(Y,X): inclusive deadzone, double 1.30 multiplication,
  pre-mix clamp/truncation, independent side clamps; no PROS dependencies.
- Pure/stateful brake_step(state,mixed,feedback): two targets, enabled/coast state,
  feedback epoch and validity. Both-zero activation and shared rebasing exactly
  as audited for valid inputs. Reject invalid feedback before arithmetic/casts.
- Feedback adapter: signed P6/P3 only, explicit units and epoch handling; all
  hardware reads outside the math core. Never average silently.
- Thin output adapter: final symmetric bound and the legacy floating-to-integer
  millivolt conversion, with mode/ownership authorization immediately before
  writing. Preserve existing signed groups and startup policy. Do not replace
  move_voltage conversion with pros::MotorGroup::move without a rounding audit.
- Lifecycle coordinator: safe stop/ownership handoff, driver-entry BRAKE/rebase,
  one-way UP coast latch and restoration, bounded teardown and fault reporting.
  Driver output authorization remains separate from chassis/navigation readiness.

No mechanism controls or navigation algorithms belong in the driver module.
A later explicit commissioning gate can enable manual driver control independently
of qualified autonomous geometry, but only with confirmed motor directions,
feedback units and output ownership. Do not expose the Phase 2A operational
constructor merely to obtain driver motors.

## 6. Proposed tests and physical acceptance

### Host tests (planned, not executed)

1. All 65,025 valid Y/X pairs [-127,127]^2 against an independently specified
   golden mixer; exact integer equality. Include the table, +/-5 vs +/-6,
   +/-97 vs +/-98 turn saturation, forward/reverse corners and residual +/-1.
2. Millivolt conversion golden values for all logical outputs [-127,127],
   especially positive/negative truncation. Do not substitute PROS move rounding.
3. Stateful sequences: entry at nonzero positions, move/release/coast drift,
   one zero side, target sampling on the last moving tick, reverse motion,
   UP edge/held/second edge and re-entry. Check both targets each step.
4. Brake errors near truncation boundaries and saturation, plus NaN, infinity,
   PROS error sentinel, stale/missing feedback and out-of-range conversion.
5. Unit/epoch scenarios: counts, degrees, rotations; asymmetric units; right-only
   LemLib tare; recalibration; software-origin shifts; sign normalization exactly
   once; first motor differs from second to catch accidental averaging.
6. Ownership mock traces: delayed native final stop, queued commands, disabled
   during calculation, immediate mode flips, cancellation timeout. No driver write
   before navigation acknowledgement; no old owner write after lease transfer.
7. Timing semantics: preserve delay-after-work behavior and keep brake gain
   independent of dt; validate watchdog behavior under slow telemetry/service.
8. IMU failure and calibration deadline: reject autonomous enable/fallback;
   explicitly test the chosen manual-driver policy without claiming pose health.

No unit-test source or executable was created in this audit.

### Later physical acceptance (requires separate authorization)

First make passive captures with the robot safely supported: confirm four motors,
ports/directions, P6/P3 selected units/gearing/reversal and position/raw deltas;
confirm expected origin changes during calibration and first-motor feedback.
Then qualify low-risk powered driver tests under the team's supervision:
forward/backward and clockwise turn response; deadzone and one-side-zero behavior;
release/hold versus UP coast; entry with nonzero positions without a lurch;
disable/autonomous/driver transitions; cancellation with delayed navigation exit.
Record requested commands, feedback, targets, mode/lease and timestamps.
Approve quantitative stop/hold tolerances with the team rather than inventing them.
No mechanisms or autonomous scoring are part of those driver acceptance tests.

## 7. Unresolved blockers and deliberate limits

- Actual selected encoder units/software gearing and physical P6/P3 sign/scale
  must be captured. Source formula and archive logic alone cannot certify them.
- No previously uploaded firmware identity or motor behavior was verified.
  No exhaustive archive decompilation or formal behavioral equivalence proof.
- Worker completion/ownership handoff and finite/error guards need implementation
  and tests before any Phase 2B output enable.
- Track width, tracker placement/polarity, PID tuning and IMU health still block
  operational navigation; the known LemLib near-target >=60 speed issue remains
  unresolved and the library remains unmodified.
- The existing tracker comment/attachment, claw polarity and lift qualification
  inconsistencies also exist in the frozen checkpoint; they are not local drift
  and must be resolved in the corresponding later phases.

## 8. Preservation and stop point

Only migration documentation and these audit reports may change. No runtime
source, dependencies, original project/Git state, remote branches, firmware or
robot settings are changed. Read-only archive inspection uses ar t, nm and
objdump without extraction, relinking or archive writes. No compilation, upload
or hardware test was performed in this audit. Phase 2B implementation awaits
explicit authorization.


### Reproducing the read-only archive checks

The inspected archive is the original firmware/EZ-Template.a; no members were
extracted or rewritten. Representative commands (PowerShell, inspection only):

~~~powershell
$toolBin = 'C:\Users\vadla\AppData\Roaming\Code\User\globalStorage\sigbots.pros\install\pros-toolchain-windows\usr\bin'
$archive = 'C:\Users\vadla\Downloads\2474V Startup Recovery\firmware\EZ-Template.a'
& "$toolBin\arm-none-eabi-ar.exe" t $archive
& "$toolBin\arm-none-eabi-nm.exe" -A $archive
& "$toolBin\arm-none-eabi-objdump.exe" -dr --disassemble=_ZN2ez5Drive36opcontrol_joystick_threshold_iterateEii $archive
& "$toolBin\arm-none-eabi-objdump.exe" -dr --disassemble=_ZN2ez5Drive31opcontrol_drive_activebrake_setEdddd $archive
& "$toolBin\arm-none-eabi-objdump.exe" -dr --disassemble=_ZN2ez5Drive39opcontrol_drive_activebrake_targets_setEv $archive
& "$toolBin\arm-none-eabi-objdump.exe" -dr --disassemble=_ZN2ez3PID11raw_computeEv $archive
~~~

These commands inspect object machine code and relocations, not motor hardware.

### Completed preservation verification

Before/after SHA-256 file-manifest digests matched:
- Original project: 15,755 files, including Git state and firmware archives;
  765D278CC92D517BE8E1FFA8BB9CAEDDE590420E58D6CAD8A09FDD752AC90125.
- New LemLib project excluding docs: 590 files, including runtime source,
  dependencies and the user's build artifacts;
  03BD3CBFFCC0F25098C9799FA13DA2255EBFC8EDA0D9CE3311E516A496EB23B7.

Only docs/MIGRATION_STATUS.md, docs/PHASE_2B_DRIVER_CONTROL_AUDIT.md and
 docs/PHASE_2B_SOURCE_EQUIVALENCE.md were written during this audit.
No Phase 2B runtime implementation, compilation, upload or hardware operation occurred.
