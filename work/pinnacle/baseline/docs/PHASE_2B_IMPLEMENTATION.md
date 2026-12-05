# Valkyrie LemLib — Phase 2B implementation (host-tested, firmware build pending)

## Scope and installation

Additive files only. Copy the contents of the patch's include, src, tests and docs
folders into the existing 2474V-LemLib project. Do not replace existing files.
No changes to main.cpp, chassis.cpp, chassis.hpp, robot_config.hpp, project.pros,
Makefile, common.mk, firmware, vendor headers or the original EZ project.
The previous Phase 2A build succeeded in the user's VS Code terminal. The supplied
MIGRATION_STATUS.md still contains an earlier sandbox failure; retain it as history.
This document supersedes that status for the new additions only.

The module is deliberately disconnected from the competition lifecycle. There is
no instantiated driver, hardware adapter, controller, motor, or task in this patch.
Do not upload. Mechanisms and navigation remain disabled. Final ARM compile/link
must be performed on the user's machine using the installed PROS terminal.

## Implementation

- driver_control.hpp/.cpp: exact valid-input legacy mixer and voltage rounding;
  nominal count-based encoder normalization; active braking; a serialized lease
  model; a testable driver session using a hardware interface.
- driver_pros_adapter.hpp/.cpp: references to existing motor groups and controller;
  no extra motor handles, no encoder setters or taring, no native navigation code.
  Reads the first signed motor per side, validates signed ports and blue gearsets,
  checks read errors and selected units, and attempts both-side zero on output
  errors or observed mode changes. Checks group operation return codes and errno.
- tests: host core tests and adapter tests using an intentionally minimal fake PROS
  interface. The fake headers are ONLY under tests/mock_pros and must never be
  included in the V5 build. Makefile/common.mk compile src, not tests.

### Exact behavior and deliberate differences

Legacy sources: frozen commit bf8f7984f09448589ccc67e9e4d6c59a2722ae6d,
src/main.cpp, patches/EZ-Template/drive.cpp, patches/EZ-Template/PID.cpp;
EZ-Template v3.2.2 src/EZ-Template/drive/user_input.cpp. See the existing Phase 2B
source-equivalence and driver audit reports. PROS adapter method signatures checked
against PROS 4.2.1 include/pros/motor_group.hpp, abstract_motor.hpp and misc.hpp.

Mixer: inclusive +/-5 deadzone, double 1.30 turn multiplier, turn clamp then
truncate, independently clamp mixed sides. Signed group handles {-6,4}/{-3,2}
are used unchanged. Millivolts = trunc(command * (12000.0/127.0)).
Active braking uses both first-motor positions: during any nonzero mixed command
refresh both targets; both neutral invokes 3.0*(target-feedback). No independent
hold on a zero-command side. Entry rebases without tare; UP edge selects COAST
and disables active braking for the session; clean stop restores BRAKE. No HOLD.
Invalid/overflowing readings, output errors and authorization faults fail closed;
finite hold outputs are clamped before converting to int, unlike the potentially
unsafe legacy conversion. Invalid feedback even during coast stops the session;
this is a deliberate safety difference. Entry attempts zero before setting BRAKE.

Feedback: 300 nominal counts/motor output revolution, 400 counts/wheel revolution,
2.75-inch wheel diameter; ticks/inch = 400/(2.75*pi). Counts use integer truncation
before conversion. Rotation and degree readings are converted to nominal counts
first. Fractional representation can change quantization by a count near a boundary.
This is parity with the intended count-based scale, NOT proven live parity with
legacy firmware; its original selected encoder units were unknown. Do not pass
legacy_scale_qualified=true until physical evidence confirms the intended scale.
Adapter reads units before and after first-motor position. Unit change during a
session faults. Epoch must be externally advanced on any tare or reconfiguration;
a same-unit unreported tare cannot be reliably inferred from position alone.
The provisional 100 ms feedback age checks acquisition duration/age, not underlying
V5 sensor update freshness. Confirm real bus freshness and timing in Phase 2D/3.

### Ownership contract and remaining safety work

Ownership and Session are single-owner, serialized interfaces, not thread-safe
schedulers. No real navigation worker is implemented. Future lifecycle must
hold an appropriate lock or use a single dispatcher around ownership and writes.
Only acknowledge a matching quiescence ticket AFTER all native writers (including
queued requests) have actually returned from their final motor writes and the
required stop has succeeded. Cancellation flags or 10 ms waits are insufficient.
Grant requires a matching acknowledgement, driver mode and >=1500 ms uptime.
Clean driver stop attempts zero on both groups and BRAKE restoration before release.
Faulted releases do not allow a new grant. Fault recovery must be designed explicitly
later; do not recreate state simply to bypass a fault. Normal mode transitions
should invoke clean stop before handing off; if tick observes a transition first,
it conservatively faults. No automatic recovery is included in this phase.
A stale lease cannot command the Session. The raw adapter is NOT a standalone
authorization boundary; keep it private to the eventual single owner. Group writes
are sequential, not atomic. The adapter rechecks mode and attempts both-side zero
on errors but cannot guarantee physical stop on device failure or task starvation.
No independent watchdog, worker join, periodic driver loop, or hardware test is
implemented. Later integrate the original 10 ms delay-after-work loop and watchdog.
LemLib calibration changes right group units/tare with this sensor layout; do not
change units of an active fallback tracker. Rebase after all authorized changes.

## Executed tests

Host: GNU g++ 14.2.0, C++17 and C++23, -Wall -Wextra -Werror -pedantic,
UndefinedBehaviorSanitizer, fail on UB.
Each language mode:
- 65,025 joystick input pairs against the original two-sign-inversion mixer oracle.
- All 255 valid logical voltage commands, boundary/error tests, encoder normalization,
  stateful braking, one-side zero, neutral, UP coast, epoch and unit changes,
  delayed/stale acknowledgements, disabled/autonomous/startup gating, stale lease,
  mode change during computation and failed zero/write cases.
- 65,365 total core assertions (includes the 65,025 mixer cases).
- 21 fake-PROS adapter assertions: first-motor selection, mixed encoder units,
  wrong gearing/ports, disconnected controller, brake and voltage mapping,
  partial write, observed disable between side writes, startup inhibit, failed zero.
All passed in both language modes. No sanitizer error. This is not an ARM test,
real PROS runtime test, actual device test or proof of physical brake equivalence.

Reproduce with a native host g++ (Linux shell, from project root):

```sh
g++ -std=c++23 -Wall -Wextra -Werror -pedantic -fsanitize=undefined -fno-sanitize-recover=all -Iinclude src/driver_control.cpp tests/driver_control_test.cpp -o /tmp/valkyrie_core
/tmp/valkyrie_core
g++ -std=c++23 -Wall -Wextra -Werror -pedantic -fsanitize=undefined -fno-sanitize-recover=all -Itests/mock_pros -Iinclude src/driver_control.cpp src/driver_pros_adapter.cpp tests/driver_pros_adapter_test.cpp -o /tmp/valkyrie_adapter
/tmp/valkyrie_adapter
```

## Next step

In the VS Code PROS Integrated Terminal (PowerShell):

```powershell
Set-Location -LiteralPath 'C:\Users\vadla\Downloads\2474V-LemLib'
pros make clean
if ($LASTEXITCODE -eq 0) { pros make }
```

Expect src/driver_control.cpp and src/driver_pros_adapter.cpp to compile along
with chassis.cpp and main.cpp. Do not upload. Report full compiler output.
Phase 2B remains firmware-build pending. Then review results and migrate mechanisms
before live lifecycle integration. Geometry, physical polarity, encoder scale,
IMU health, actual worker handoff, and low-speed navigation output limits remain
unqualified. No prior project file was available to modify directly in this chat.
