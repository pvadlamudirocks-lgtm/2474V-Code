# 2474V LemLib V9 — Match continuity change and disposition report

## Scope and verification
Base: original 2026-12-05 local source archive plus V1–V8 patches, in order. Verified 643 archived src/include file entries byte-for-byte against the V8 baseline. Compared every file in both reconstructed trees: 8 changed, 638 unchanged. No files added to src/include, no native firmware or current-limit configuration edits. All 21 application .cpp files passed host g++ C++20 syntax checks against the supplied project headers. Host regression executable passed all assertions listed below. No PROS target link, field-controller simulation, hardware fault injection, or physical qualification performed here. The actual robot can differ if local edits were not included in the archives.

Changed files:
- `include/continuity.hpp`
- `include/current_transient.hpp`
- `include/robot_runtime.hpp`
- `src/driver_runtime.cpp`
- `src/main.cpp`
- `src/mechanisms.cpp`
- `src/mechanisms_pros_adapter.cpp`
- `src/robot_runtime.cpp`

## Install
Requires the current installed V8 baseline. Stop the robot program; disconnect all PROS terminals; expand V9 ZIP into the project root; clean rebuild; upload slot 3; confirm upload succeeded before opening terminal. If COM3 fails, close terminal/reconnect USB/retry upload; no rebuild needed merely for the connection error. ZIP timestamps intentionally use Dec 4, 2026, 18:00 local archive time; other existing project files may still have future timestamps. The rollback ZIP restores the eight changed files byte-for-byte to V8; clean rebuild and upload after rollback. No GitHub changes.

## Policy
Ordinary drive and mechanism load protection no longer stops on a single measured current value. The existing native current limit is unchanged. A measured current >2500 mA plus verified absolute motor RPM <=5 for >=300 ms with sample gaps <=150 ms is a provisional sustained-stall stop condition. Valid moving high current is diagnostic; a missing current or velocity sample cannot prove a stall. Conservative low-power supervised diagnostics retain their independent envelope. Original open-trace/native-current paths remain native-current-only for drivetrain. The two duplicate combined-lift instantaneous >2500 checks are removed; the stationary lift-only supervised sustained-current diagnostic stays conservative. A real stalled motor can still require a stop. No native protection bypass. No new current-limit setting calls.

Ordinary drive recovery: no lifetime three-attempt cap; a failed attempt does not abandon the driver period. Rate-limit retries (100 ms between attempts), require all relevant controller inputs neutral, A released, mode valid, all required zero acknowledgements and fresh health before ownership. Nonzero commands are never blindly replayed. The old standalone-only blocking UP recovery loop is replaced by neutral auto-recovery; UP still controls coast in normal driving. On a drivetrain-health hold, stationary mechanisms may operate only if all four drive zeros are acknowledged and existing mechanism and mode checks pass; this includes field driver. An independent 100 ms watchdog, A/controller and competition-mode checks supervise this isolated session. Normal owner loss also stops previously active mechanism outputs. On a failed motor stop, pending-stop service continues to seek acknowledgements; it never declares a failed write successful.

## All earlier audit IDs: disposition
The previous audit enumerated 81 conditions (15 D + 12 S + 18 M + 9 O + 27 A), not 57 independent bugs. Many were safety/qualification or physical conditions. This table covers every ID and distinguishes changes from retained conditions. “Mitigated” is a source-level change, not a physical pass.

| ID | Disposition | V9 behavior / remaining condition |
|---|---|---|
| D01 | Removed immediate trip | 3432 mA single sample cannot trigger the ordinary current guard. |
| D02 | Mitigated | Current alone cannot trip; sustained verified near-zero RPM plus high current can stop. |
| D03 | Retained, recovery improved | Bit 8 bridge overcurrent remains blocking until fresh healthy report. Native protection retained. |
| D04 | Retained, recovery improved | Unknown electrical bits remain blocking; no assumption of safety. |
| D05 | Mitigated | Retry invalid device read, hold at zero, fresh recovery; confirmed disconnect still stops. |
| D06 | Mitigated | Immediate fresh temperature-read retry; persistent failure still blocks. |
| D07 | Retained | 65 C drive thermal stop, native thermal regulation unchanged. |
| D08 | Mitigated | Left write failure revokes ownership, verified zeros, neutral recovery without finite attempt cap. |
| D09 | Mitigated | Same for right write failure. |
| D10 | Mitigated | Brake write failure enters verified recovery; no powered retry. |
| D11 | Mitigated | Up to 3 zero/brake write attempts, then pending stop service and fresh recovery. |
| D12 | Mitigated | Watchdog still stops a stalled driver loop; recoverable once service returns. |
| D13 | Retained | Controller or motor disconnect still requires valid reconnection and neutral recovery. |
| D14 | Retained | Invalid joystick reading zeros outputs; neutral rearm. |
| D15 | Mitigated | Failed eligible recovery attempts continue within driver period. |
| S01 | Mitigated | Lock wait default 20 ms; unresolved lock contention still revokes and is recoverable. |
| S02 | Mitigated | Same; mechanism faults can recover independently after confirmed zeros. |
| S03 | Mitigated | Same for transition lock; no unowned lock access. |
| S04 | Mitigated | 100 ms heartbeat preserved; fresh verified driver rearm. |
| S05 | Retained | Autonomous lift/route heartbeat remains required; do not resume stale motion. |
| S06 | Removed cap | No fixed three-event lifetime recovery budget. |
| S07 | Mitigated | Failed eligible recovery does not end driver loop. |
| S08 | Mitigated | Only at a new autonomous request, prior latch may clear after confirmed zeros, valid localization and fresh health. No mid-route latch clearing. |
| S09 | Mitigated | Zero writes retried; pending stop remains until acknowledgement; no false release. |
| S10 | Retained | Required competition service creation failure cannot be ignored. |
| S11 | Retained | Required watchdog service creation failure cannot be ignored. |
| S12 | Open | Native motion drain uses synchronous library mutex; target runtime transition stress testing remains necessary. |
| M01 | Removed immediate trip | Common sustained high-current/stall guard instead of 3000 mA single-sample cutoff. |
| M02 | Mitigated | High current alone does not reject a mechanism command. |
| M03 | Retained | 50 C lift/Toggle measured thermal cutoff unchanged. Native protection remains. |
| M04 | Retained | Wrong hardware/gear/port configuration not accepted. |
| M05 | Mitigated | Fresh device/temperature read retries, neutral local recovery; persistent communication failure still blocks. |
| M06 | Mitigated | Up to 3 fresh P16 reads; invalid feedback remains a real lift fault. No P16 reset on recovery. |
| M07 | Retained / measurement required | Directional travel limits and automatic envelopes unchanged. |
| M08 | Retained | Preset timeout prevents indefinite power; manual controls remain available. |
| M09 | Retained | Update gap requires zero and fresh neutral; watchdog covers stationary service. |
| M10 | Mitigated | Local lift/Toggle rearm; verified zero retries; isolated Toggle rearm after button release. |
| M11 | Mitigated | Zero retry then pending stop; cannot continue if mechanism stop is genuinely unconfirmed. |
| M12 | Mitigated | Same for Toggle. |
| M13 | Mitigated | Temporary session-zero failure no longer destroys lift homing; eligible quarantine can recover. |
| M14 | Retained | Failed claw write leaves claw position unknown; no assumed pneumatic state. |
| M15 | Retained | Invalid mechanism input pauses affected outputs. |
| M16 | Retained | Conflicting lift commands zero lift. |
| M17 | Retained | Conflicting Toggle commands zero Toggle. |
| M18 | Mitigated | Recoverable quarantine can clear on valid neutral, valid P16/health and zeros; actual latched feedback fault remains. |
| O01 | Mitigated | One immediate fresh critical read retry; persistent failure invalidates odometry. |
| O02 | Mitigated | Same. |
| O03 | Mitigated | Same. |
| O04 | Mitigated | Fresh IMU status retry; invalid status still blocks coordinate autonomous. |
| O05 | Mitigated | Fresh encoder read retry; existing direct driver fallback preserved. |
| O06 | Retained | Incorrect encoder units cannot yield trusted coordinates. |
| O07 | Retained | Incorrect gearing cannot yield trusted coordinates. |
| O08 | Retained | Nonfinite pose invalid; no fabricated coordinates. |
| O09 | Physical | Wheel slip/contact and offset qualification require physical tests. |
| A01 | Open | Default interface 2 unchanged; still a diagnostic. A physically qualified route must be selected. |
| A02 | Retained | Supervised diagnostic refuses official field control. Do not unlock diagnostic as match routine. |
| A03 | Retained | No false declaration of field/preload qualification. |
| A04 | Mitigated | Fresh new-period recovery of old latch; genuine active faults still reject. |
| A05 | Retained | Actual lift reference and mechanism startup required where relevant. |
| A06 | Retained | Existing A and controller checks remain. |
| A07 | Retained | Heartbeat watchdog unchanged; timing qualification required. |
| A08 | Retained | Match/skills deadline unchanged. |
| A09 | Retained | Motion deadline unchanged; cannot leave stale native movement running. |
| A10 | Retained | Intermediate position checks; need physical route qualification. |
| A11 | Retained | Intermediate heading checks unchanged. |
| A12 | Retained | Lift staging position required for clearance. |
| A13 | Retained | Invalid/unqualified target still rejected. |
| A14 | Retained | Lift target deadline unchanged. |
| A15 | Retained | Clearance loss abort unchanged. |
| A16 | Retained / measurement required | -2 to 400 deg specialized envelope; actual P16 home/clearance bounds not validated. |
| A17 | Retained | Lift settling criteria unchanged. |
| A18 | Retained | Final lift hold criteria unchanged. |
| A19 | Retained | Final coordinate tolerance unchanged. |
| A20 | Retained | Claw release requires actual scoring conditions. |
| A21 | Retained | Failed claw command remains a real mechanism failure. |
| A22 | Retained | Ownership/mode authorization must remain. |
| A23 | Retained | Reject invalid autonomous commands. |
| A24 | Retained | No unqualified mechanism overlap. |
| A25 | Retained | Stationarity criteria unchanged. |
| A26 | Retained | Recorded preload scoring gate unchanged; route testing needed. |
| A27 | Retained | Supervised low-power limit unchanged. |

## Physical qualification and genuine failures
The source changes cannot cure a damaged H-bridge, missing motor, overheating, stalled mechanism, battery/Brain power loss or controller loss. Native firmware, real electrical fault reports, measured thermal limits, zero-output acknowledgement, safety task availability and mode/A checks remain. No reduced-drive mode is enabled, no motor automatically rewired or ignored. Persistent localization loss cannot be corrected by simply setting a pose. The P7/P5 offsets, chassis tuning, movement commands and all route coordinates are unchanged. Loaded autonomous, exact P16 minimum/maximum/clearance/score, field authorization and official mode transitions are still unqualified. Default build interface 2 selects a diagnostic, not a field-ready routine. Do not claim competition autonomous works until a route is selected and physically qualified. No changes to current limit, controller mapping, active brake gain 2.0, heading hold disabled, max voltage, L1/L2 power, lift PID, or sensor reset reference.

## Host tests executed
- Six single-spike cases 2513, 2580, 2595, 2623, 3432, 5000 mA; subsequent normal sample resets evidence.
- Moving motor at 3432 mA over 2 s does not trip. Sustained zero-speed/high-current condition trips after 300 ms, not before. Invalid samples, sampling gaps and unsigned clock rollover.
- Recovery reason allow/deny checks; electrical report classification (2/4 diagnostic, 8/unknown blocking).
- Mock mechanism startup, one failed zero command during driver session entry, successful reentry without additional P16 reset; upward and downward command powers; genuine invalid feedback stops lift and remains faulted.
- Exhaustive 65,025 valid joystick combinations and heading hold OFF.
- 21 application translation units host syntax check. No target link or real-time concurrency/fault injection test performed.

## Next validation
1. Clean compile and upload V9 (confirm successful upload). Cool drivetrain before powered test. Verify normal driver movement, brake/release, neutral and emergency A; stop if unpredictable.
2. Verify L1/L2 and claw/Toggle independently, no mechanical end-stop loading. Record raw joystick and motor telemetry.
3. On a supervised competition-switch simulation, verify disabled -> autonomous -> disabled -> driver; diagnostic remains blocked in official field mode. Complete P16 measurements and select/qualify the real preload route before use.
4. Keep V8 rollback. Do not assume source-level checks prove competition reliability.
