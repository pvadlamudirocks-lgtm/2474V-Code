# Motor fault tolerance — operator handoff

No robot upload was performed. These are offline-tested builds, not physical qualification. Persistent P2/P3 fault 2 or 6 is an electrical blocker. Do not attempt a powered test by suppressing the fault, cycling the program repeatedly, increasing current/temperature limits or assuming RPM proves health.

## Exact PowerShell build and test commands

Run from PowerShell with the installed VS Code PROS toolchain available. The wrapper selects that installed CLI/toolchain and confines build state to this project.

```powershell
Set-Location -LiteralPath 'C:\Users\vadla\Downloads\2474V-LemLib-2E'
$env:MAKEFLAGS='-j4'
.\tools\test_motor_tolerance.ps1
.\tools\build_alliance_variants.ps1
.\tools\verify_motor_variants.ps1
.\tools\verify_motor_preservation.ps1
```

The all-variant command clean-builds Red Interface8/alliance1, Blue Interface8/alliance2, calibration-only Interface9/alliance0, and diagnostic Interface2/alliance0 sequentially. It saves binaries and source/binary SHA manifests in `work\alliance-artifacts`. Its last `bin` is **Interface2**, not calibration. For a later explicitly authorized calibration deployment, rebuild the desired variant first:

```powershell
.\tools\build_pinnacle.ps1 -Clean -Interface 9 -Calibration 0 -Alliance 0
```

No upload command is included. Red/Blue alternatives, without changing source:

```powershell
.\tools\build_pinnacle.ps1 -Clean -Interface 8 -Calibration 0 -Alliance 1
.\tools\build_pinnacle.ps1 -Clean -Interface 8 -Calibration 0 -Alliance 2
```

## Read-only inspection and supervised physical acceptance

1. Inspect and repair the recurring P2/P3 electrical problem before powered drivetrain testing. Confirm port, cable, connector and motor condition with appropriate power isolation and support. Follow manufacturer safety practices; do not deliberately create electrical faults.
2. On a later authorized run, open **MOTORS** on the Brain's top-right header. Eight ports should appear. `F` is the current mask, `L` is retained electrical history. `HB` means H-bridge, `OC` motor-current, `BOC` bridge-current and `T` thermal. REPAIR requires inspection, not a controller gesture. BACK returns to the normal dashboard. Flex11/12 and arm17 are reserved, not active motors.
3. Capture `MOTOR_HEALTH` terminal records if available. Confirm valid device status, per-API errno, units/cartridge, intended request versus measured feedback, and all eight timestamps. No terminal connection is required for motor control. Logs are bounded and may drop under pressure; retained masks remain in memory.
4. With a physically safe, supported robot and clear area, verify all actual wheel/mechanism signs, existing B/X manual Toggle, lift and claw mappings, coast/active braking, A emergency stop, release-to-stop and field disabled transitions. Do not enable automatic Optical or autonomous gates.
5. After repaired hardware is healthy, a transient *software/API* read-injection test may be supervised by qualified personnel: outputs must first reach actual zero, the Brain must indicate NEUTRAL, displaced sticks/buttons must not rearm, and valid neutral/fresh health must resume only subsequent commands. Offline tests already inject these cases without hardware. Do not unplug a moving robot to simulate this.
6. Verify quarantine leaves the coordinated lift stopped and cannot re-home or unexpectedly move the claw. Manual Toggle may remain available only when its health and previous claw state are known and both stops succeeded. An unknown stop must interrupt all control. Do not simulate lift motor loss under load; secure the mechanism first.
7. Measure driver-loop/observer timing, terminal saturation, watchdog behavior, real stopping distance, dashboard legibility and repeated fault/recovery behavior. Sampling is nominally160ms per eight-port sweep; timing is not physically certified.

Reduced-drive output is not implemented/enabled, even if the pure eligibility tests pass. One motor per side is not automatically safe. Separate implementation, confirmed electrical isolation and measured drag/balance/limits are required before any manual degraded-drive qualification. Autonomous additionally needs independent control authority, localization, clearance and route qualification. No controller input was invented as Match Loader clearance authorization.

## Rollback

The pre-change project evidence and original source are in `backups\motor-tolerance-20261204-100043\pre-motor-tolerance.zip`; verify SHA `31BAE6AFC634A0C310DF748FD27207F26ADDE3343E0104F0108E69B12ABD9BFF`. Extract into a **new inspection directory**, compare its internal manifest and `work\motor-changed-files.csv`, and deliberately restore only reviewed changes if rollback is later requested. Do not overwrite newer robot work, current backups or the EZ-Template reference. This task did not perform a rollback or alter Git history.
