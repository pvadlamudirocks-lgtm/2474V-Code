# Valkyrie Phase 2A migration status

Phase 2A implementation only. Navigation and all mechanism outputs remain disabled.
Do not proceed to driver controls, mechanism migration, upload, or powered tests
without further authorization.

## Files and native configuration

Created include/robot_config.hpp, include/chassis.hpp, src/chassis.cpp,
docs/HARDWARE_CONFIGURATION.md and this file. Replaced the default demonstration
src/main.cpp. Build/verification logs are under work inside this project.

robot_config.hpp centralizes signed drive ports, cartridge and wheel speed,
calibrated tracker diameters, sensor ports, mechanism reservations and polarity.
Unknown track width, signed offsets, qualified sensor directions and horizontal
drift use std::nullopt. Separate lateral and angular PID plans are explicitly
untuned zero placeholders. No EZ PID gains were copied as LemLib tuning.

NativeChassisConfiguration declares native PROS motor groups, IMU, rotation
sensors, both LemLib TrackingWheel objects, Drivetrain, OdomSensors,
ControllerSettings and Chassis. The constructor is compiled against the installed
API but private, with no factory or caller; default/copy construction are deleted.
There is NO instance. It requires geometry and tuning arguments with no defaults.
This checks API compatibility without creating a chassis with invented geometry.

The two-wheel sensor plan uses vertical1=P7, horizontal1=P5, vertical2=nullptr,
horizontal2=nullptr and IMU=P20. The native library remains responsible for its
normal odometry behavior when eventually qualified; no replacement algorithm is added.

## Safety gates

- Compile-time assertion requires Phase 2A non-actuating and navigation disabled.
- No constructible application chassis, global hardware instance or actuator accessor.
- Compile-time Smart Port range/uniqueness check includes future active mechanisms.
- initialize only displays status; no IMU calibration or tracking-wheel reset.
- autonomous, disabled and competition_initialize are empty.
- opcontrol only waits with a delay; no input processing, braking, motor or ADI writes.
- No mechanism instances, sensor zeroing, background servicing or powered diagnostics.
- Changing a configuration boolean cannot enable navigation. A later reviewed
  construction/lifecycle/output-safety implementation is required.

These are software construction gates, not a claim of physical robot qualification.
A zero PID value alone is not used as a safety barrier.

## Future safety migration requirements (not implemented)

Driver controls: inclusive +/-5 deadzone; 1.30 turn multiplier; +/-127 clamping
with truncation to integer; 10 ms loop. Original opcontrol passes negative right-X
into driver_arcade_control, which negates turn again. Preserve the complete call
chain and sign behavior, not one isolated expression. Curves are zero.

Active braking: source configures EZ active-brake kP=3.0, remaining gains default
zero, and MOTOR_BRAKE_BRAKE on entry. It calls the setter to rebase targets;
the header describes position PID on joystick release. D-pad UP switches to
kP=0/coast until restoration on mode exit. Preserve target rebasing, per-side
release thresholds, encoder preservation and mode transitions. The complete
library driver-control implementation was not available among local patch
sources; verify its exact threshold/target-update behavior before Phase 2B.
Do not substitute ordinary brake mode for active position braking.

Lift: preserve green 200 RPM cartridges, command polarity and P16 native-off/+1
sign with centidegree conversion. Source L1/L2 targets are +200/-180 semantic RPM;
release or simultaneous buttons stop. Preserve fault handling, finite targets,
limits, stale-command/update handling, startup home verification and safe zeroing.
Audit the conflicting validation flags and missing presets before re-enabling
position control. No startup zero, lift command or feedback loop is migrated here.

Claw/Toggle: preserve R1 claw behavior and B/X Toggle mappings, single P19 reversal
and direction multiplication, plus finite autonomous pulse and cancellation.
Resolve claw polarity conflict first. Do not bind retired/unconfigured devices.

Competition: explicit cancellation and ownership handoff must prevent delayed
asynchronous writes after disable or a mode change. Mechanism service must remain
responsive during native asynchronous navigation. Fault/timeout must stop the
appropriate owners and forbid later scoring continuation.

Output limits: preserve finite-value guards, actual mixed left/right output
ceilings, direct arcade restrictions and cancellation. Arrival needs verified pose,
heading, timeout/fault and mechanism readiness, not merely return from a wait.
Distance correction needs configured sensors, range/angle/offset validation,
freshness checks and route-specific applicability; no blanket pose snapping.

## LemLib 0.5.6 near-target limit issue

Verified in tagged [moveToPoint](https://raw.githubusercontent.com/LemLib/LemLib/v0.5.6/src/lemlib/chassis/motions/moveToPoint.cpp)
and [moveToPose](https://raw.githubusercontent.com/LemLib/LemLib/v0.5.6/src/lemlib/chassis/motions/moveToPose.cpp):
on entering the settling region (distance below 7.5 inches), each replaces
maxSpeed using the previous lateral output with a floor of 60.
Therefore a requested speed below 60 is not a guaranteed output ceiling.
Resolve actual output enforcement before powered precision testing.
No library source, header or archive is patched in this phase.

## Future autonomous architecture

Retain native moveToPoint, moveToPose, turnToHeading, swingToHeading, reverse
movement, motion chaining, per-motion parameters, cancellation and pose resets.
Add robot-specific waypoint/pose recording, route-specific distance resets,
fast transit then controlled precision approaches, concurrent lift/drivetrain
service, and reusable scoring/acquisition operations in later authorized phases.

Planned routes only:
1. RECF Pinnacle: preload and two additional matchloader stack deliveries.
2. VEX Override: Toggle, preload and two wall-pin deliveries.
3. Programming skills.

No route or replacement navigation algorithm is implemented.

## Build verification

Existing toolchain discovered at:
C:\Users\vadla\AppData\Roaming\Code\User\globalStorage\sigbots.pros\install

ARM compiler reports GNU 14.3.1 (Arm GNU Toolchain 14.3.Rel1).
PROS CLI executable is present; the user's supplied version is 3.5.6.
Running pros.exe --version in this sandbox fails because its startup tries to save
AppData\Roaming\PROS\cli.pros. That write was denied; global access was not expanded.

Using the toolchain usr\bin only in the child process PATH, make clean was attempted
with explicit cwd C:\Users\vadla\Downloads\2474V-LemLib. It failed before recipes
ran: MSYS NtCreateDirectoryObject returned 0xC0000022 (access denied).
The guarded follow-on make -j2 was not executed. This is NOT a successful clean build.
No permanent PATH or dependency changes were made.

Build fallback in the working VS Code PROS Integrated Terminal (PowerShell):

~~~powershell
Set-Location -LiteralPath 'C:\Users\vadla\Downloads\2474V-LemLib'
pros make clean
if ($LASTEXITCODE -eq 0) { pros make }
~~~

Do not upload. See the final verification section below for additional checks.

## Project identity and preservation

project.pros must remain byte-identical: project_name 2474V, description
Valkyrie LemLib, upload slot 3, target V5; kernel 4.2.1, LemLib 0.5.6, liblvgl 9.2.0.
The original reference project and its Git state are read-only.
No uploads, firmware updates, physical motor tests, remote writes, dependency
installs or upgrades are part of Phase 2A.


## Additional verification results

ARM syntax/type check actually executed against both translation units:

~~~powershell
$toolBin = 'C:\Users\vadla\AppData\Roaming\Code\User\globalStorage\sigbots.pros\install\pros-toolchain-windows\usr\bin'
Set-Location -LiteralPath 'C:\Users\vadla\Downloads\2474V-LemLib'
$env:TMP = Join-Path (Get-Location).Path 'work\tmp'
$env:TEMP = $env:TMP
& "$toolBin\arm-none-eabi-g++.exe" -fsyntax-only -mcpu=cortex-a9 -mfpu=neon-fp16 -mfloat-abi=hard -mthumb -std=gnu++23 -D_PROS_INCLUDE_LIBLVGL_LLEMU_H -D_PROS_INCLUDE_LIBLVGL_LLEMU_HPP -Iinclude -Wall -Wextra src/main.cpp src/chassis.cpp
~~~

Result: exit 0. Both translation units and the inaccessible native constructor
passed type checking, including static port and construction-gate assertions.
Only the existing LemLib logger/baseSink.hpp emitted missing-field-initializer
warnings for Message::message; the dependency was not modified.
This check does not produce or link firmware and does not replace the clean build.
The pre-existing bin/ artifacts predate Phase 2A and are NOT validated Phase 2A binaries.

Attempted clean-build invocation used the same toolBin and project cwd:

~~~powershell
$env:PATH = $toolBin + ';' + $env:PATH # process-local only
& "$toolBin\make.exe" clean
# The next command was guarded on a successful clean and did not run:
# & "$toolBin\make.exe" -j2
~~~

Clean exit code: -1073741502. Evidence: work/phase2a-clean.log.
Syntax evidence: work/phase2a-syntax.log. No robot upload was attempted.

Original control detail for later migration: B calls toggle_run; X calls
 toggle_run_reverse; both/neither stop. R1 uses the claw edge handler, with R2
also supplied to claw_driver_control. Preserve and review that full behavior.

## Final preservation verification

Before/after SHA-256 manifest digests matched across all 15,755 original-project
files, including hidden/Git files and firmware archives:
765D278CC92D517BE8E1FFA8BB9CAEDDE590420E58D6CAD8A09FDD752AC90125.
No original-project file content or file inventory changed.

New project.pros also remained byte-identical (SHA-256):
B7B3A8F8FC39233D7CC025AFD57539C6D15E3779DB43E9C070B4BDABD0A0C667.
Confirmed project 2474V, description Valkyrie LemLib, slot 3, target V5,
LemLib 0.5.6, PROS kernel 4.2.1 and liblvgl 9.2.0.

Phase 2A code and documentation are complete; clean build/link remain pending
in the working VS Code PROS terminal due to the sandbox MSYS failure.
No upload, physical test, dependency change, firmware change or GitHub push occurred.
