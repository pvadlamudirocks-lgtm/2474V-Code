# Match continuity and reliability audit — December 3, 2026

## Result and immediate physical blockers

The current rapid calibration/dashboard project was preserved, compared with the delivered 20261203-194436 ZIP, audited and corrected in place. This is offline software verification, not match or robot qualification. No upload, dependency change, Git rewrite, tuning change or new trajectory authorization was performed.

**Persistent P2/P3 fault2 is a real powered-control blocker in this implementation.** Installed PROS motors.h defines 0x02 as MOTOR_FAULT_DRIVER_FAULT (H-bridge), not an ordinary overcurrent-limiting indication. The prior shared native check admitted bit2 through its `~7u` mask, and normal manual control did not poll that application health gate. This was a previously existing defect, not a harmless historical flag. Bit2 now rejects every drive port in every native health mode. Manual acquisition and the existing monitor use a drive-only version of the same health check, independent of lift/odometry. No P2/P3 exception was added. Firmware current limiting remains enabled.

The audit also found legacy P14 H-bridge exceptions in two lift diagnostic health paths and missing application electrical/thermal/current reads in the mechanism adapter. Those exceptions were removed and mechanism checks now use the existing lift/Toggle 50C and 2500mA limits. A persistent P14 fault2 must be physically resolved; reducing voltage is not authorization to ignore it. A mechanism fault permits drive-only operation only after independently confirmed lift/Toggle zero writes. Do not bypass these checks to collect tomorrow's calibration data.

## Preservation and baseline

New pre-audit backup: `backups/continuity-audit-20261203-201251/project.zip`, manifest.csv and git-status.txt. All928 entries passed length and SHA-256 verification. ZIP SHA-256: `9E47E2074C29799DDFBD9E8F84F0258B62F0236E0D26F0DC802BE3FCA9BAB314`.

The exact pre-edit source was compared against rapid package `2474V_Rapid_Calibration_Dashboard_20261203-194436.zip`; its SHA-256 remains `D5E149021F94FC7FBA023FEF01F9346140AAA9217C4D0F6B3288EBD4FF1D1457`. All801 pre-edit src/include/tests/tools/docs entries matched. This includes the local continuous recorder and guided/Brain functionality, not an older Git snapshot.

Protected byte-for-byte checks cover V8/autons.cpp, command authoring, chassis.cpp, robot/pinnacle configuration, drive math/heading hold, lift control, mechanism state machine, navigation/chaining, rapid workflow/menu/logger, Makefile/common.mk/project.pros, firmware, vendor library source and static dependencies. They remain unchanged. Motor mappings, blue gearing, wheel/odometry offsets, PID gains, driver button mappings and mechanism powers were not tuned. Driver runtime changes add fault observations; output math is unchanged. Existing electrical protection omissions are deliberately corrected, so behavior during actual unsafe faults changes.

The read-only EZ-Template project was not modified, checked out, fetched into or used as a build directory. Existing Git branches/checkpoints and old evidence packages remain untouched. This task did not request a new commit/push.

## Interruption inventory and scope

`INTERRUPTION_INVENTORY.csv` indexes1496 owned/reference source lines across82 files. Each row provides file/function/line, exact triggering source, build reachability, subsystem, effect, justification, recovery, change, evidence and remaining physical risk. Normal returns and loop exits are included and explicitly distinguished from global aborts. `AUDIT_MATRIX.csv` and `AUDIT_MATRIX.md` organize22 reviewed contracts.

The inventory covers all20 active src translation units, owned top-level headers and six native compatibility reference methods. SDK headers and linked archive internals are a separate evidence boundary: it is not possible to prove every PROS firmware error path, allocator outcome or scheduling interleaving from the available source. An inventory of source lines is not a formal exhaustive state-space proof. Dense inline statements retain their full exact source; namespace/static initializers are identified as such rather than assigned a fictitious function. Tests exercise high-risk reachable policies; not every CSV row has an individually injected hardware test.

Actual Red/Blue builds select Interface8, whose native review/field/preload gates remain false and whose authored route is empty. The strict stage executor is currently locked, not a reachable competition scoring routine. Interface9 denies powered autonomous and uses standalone driver calibration. Interface2 selects the existing supervised lift/drive overlap diagnostic. Interfaces0–7 retain older diagnostic/recorded routes; V8 remains preserved. Main callbacks publish mode generations to one persistent competition service.

## Implemented corrections and before/after behavior

| Condition | Before | After | Safety retained |
|---|---|---|---|
|Foreground control lock|TIMEOUT_MAX wrapper; unconditional give|All66 sites check acquisition (actuator/control5ms, optional observations0ms) and return without accessing protected state on failure|Authority revoked; deferred serialized stop; never give an unowned mutex|
|Background monitor lock contention|Could wait indefinitely behind transition/mechanism owner|take0 and defer one pass|No false fault for expected contention; no second motor writer|
|Control lock timeout|No bounded policy|Fault/owner revocation and pending stop in existing monitor|Cannot resume until actual zeros verified; no pretend lock ownership|
|Failed zero/brake ACK|Some callers ignored a failure during stop|Unknown stop retains global latch/pending stop; monitor retries zero under existing locks|No nonzero continuation while hardware state unknown|
|Between-side driver revocation|Only mode rechecked|Owner and fault also rechecked after each side write|Right nonzero suppressed after left-side mode/owner loss|
|Driver heartbeat >100ms|Stopped, owner revoked, current period unrecoverable|Same100ms stop; returning loop may use verified zero/health/controller/mode recovery and neutral rearm|Existing three-recovery-per-period limit retained|
|Transient critical drive API read|Immediate stop, no same-period driver recovery|Stop first; whitelist permits rearm only after fresh valid drive health and zero/brake ACK|No cached/fabricated feedback and no electrical/thermal auto-clear|
|Persistent write/recovery failures|Three cycles then driver loop ends|Budget unchanged; rejected/accepted attempts retained|No automatic endless recovery oscillation|
|Driver localization failure|Heading assist disabled; encoder failure leads to arcade fallback|Behavior preserved; retained degraded event|No dependence on optional localization for direct arcade|
|Mechanism stop short circuit|A failed lift zero could suppress the Toggle zero in one branch|Both stop writes always attempted independently|Unconfirmed either zero still stops the driver|
|P2/P3 H-bridge fault|Shared native mask admitted2; manual path lacked this health gate|Unconditional bit2 rejection; manual entry and50ms existing monitor check|No fault-mask exception; physical repair required|
|P14 lift H-bridge exception|Diagnostic baseline exception allowed2 at reduced voltage|No H-bridge baseline exception; adapter checks electrical/current/thermal|No tuning change for healthy motors|
|Optional tasks|Creation results uninspected|Specific display/recorder/keyboard/serial failure IDs; required safety/competition handles checked|Optional failures do not authorize/revoke motors; absent required monitor blocks acquisition|
|Completed score then later failure|Route result reported failure without retained score milestone|RAM ledger preserves completed score and later abandonment separately|Remaining route still stops; no guessed recovery path|
|Fault diagnostics|Reason text/serial records; limited persistent event history|Fixed RAM ledger first/latest/count/span/effect/port/recovery plus dashboard event row and bounded records|Terminal loss cannot erase the in-RAM ledger; reset still clears RAM|

The5ms lock acquisition bound and50ms driver health cadence are software scheduling limits, not physically measured response guarantees. They do not change the100ms driver watchdog, original drive loop10ms delay, PID constants or motor speeds. Their real load/latency must be qualified tomorrow.

## Independently investigated concerns

**Control mutexes and ordering.** Normal ordering remains transition → output (released) → mechanism, or transition → mechanism → short output acquisition during native entry. Driver output acquires output only; driver mechanism service acquires mechanism only. Logger/display/menu uses independent take0 snapshots. The pending-stop pass never holds output and mechanism simultaneously; owner is none/faulted while it runs. All actuator/control lock failures explicitly return and request a stop; optional read-only geometry returns unavailable without a global fault. The monitor treats its expected contention as a deferred observation. No task is deleted to break a mutex. Header/library calls inside a held lock can still block: the application acquisition deadline cannot interrupt an SDK call already executing.

**Heartbeat.** Lease remains100ms. Output health, A, controller connection, mode and verified zero are checked before recovery. Driver policy resets and requires neutral; assisted braking targets rebase through the existing policy rather than retaining a stale target. The monitor test uses the actual extracted loop body at100/101ms and across unsigned clock wrap. A stale/delayed loop can still cause a safe stop; the deadline was not increased to hide scheduling defects.

**Native drain and sequential dispatcher.** Disassembly of the actual linked `firmware/LemLib.a`, not just a Git tag, shows requestMotionStart loads `0xffffffff` into Mutex::take, cancelAllMotions clears running/queued state then delays10ms, and isInMotion only reads a state flag. turnToHeading's canceled path does call endMotion in this archive, confirming the prior queue-release repair is present. Cancellation therefore is not a join. The synchronous zero-speed barrier remains; its1ms motion timeout does not bound mutex acquisition. Motor authority is revoked first. Starting a second dispatcher or abandoning/deleting the old task would permit stale queued motor writers and was not implemented. Worst-case handoff remains unresolved physically/at the library boundary.

**Three driver recoveries.** Retained to bound oscillation. A persistent electrical fault, temperature/current danger, mode revocation, unknown zero or exhausted budget is not automatically rearmed. The whitelist handles transient read/write and heartbeat failures only after safe-state validation. If failure persists during that bounded attempt, driver loop exits; deliberate mode re-entry/repair is required. This is an intentional remaining continuity limit, not a falsely claimed fix.

**Mechanism quarantine/startup.** Both motor subsystems must acknowledge zero before healthy drive can continue. Failed startup home does not fabricate P16 zero or enable mechanisms. Safe zero can permit drive-only, while unconfirmed zero blocks initialization/entry. The current shared mechanism controller has a combined health/fault contract; a false Boolean does not prove an independent lift/Toggle/claw path is qualified. Retaining independent functions would need a separately verified per-subsystem lifecycle and physical stopping/clearance evidence. No such unqualified bypass was added. New application health reads can expose existing hardware faults that the old adapter omitted.

**Autonomous entry/stages.** Lift/home, native drive health, odometry, deadlines, target validation, stationarity, current clearance and loader communication interlocks remain. Removing them would require blind navigation or unknown mechanism geometry. Optional distance rejection already skips correction and keeps original odometry; a checkpoint service/ownership failure still aborts. Required sensor docking remains fatal without its sensor. A later cycle failure retains prior completed-score evidence but abandons remaining motion. Native preload-only architecture stays independently qualified and locked; no route coordinates, sensor correction or controller-based competition loader signal was invented.

**Individual read failures.** A valid dangerous flag is treated differently from a communication/read error. Critical reads stop first; driver rearm requires a fresh actual sample. Missing/invalid optional distance/Optical/display/log data stays local. Autonomous critical pose/lift loss remains fatal because there is no independently qualified recovery. Invalid critical mechanism feedback remains quarantined until reference and safe stopping are re-established; it is not filled from stale data.

**Tasks/resources.** No new motor/control/watchdog task was created. Existing recorder and motion observer remain priority7, screen/keyboard/serial priority6; safety/competition/driver retain default8. Default stacks remain8192 bytes. Queue64KiB, history64, guided captures25, trajectory96 and ledger29 fixed entries are bounded. PROS task handles are checked after construction for required monitor/competition and optional display/recorder/keyboard/serial. Constructor allocation exceptions and SDK internal resource failures remain a boundary, not an asserted fully tested path. No repeated heap allocation was added to control; SDK native async motion allocates task closures as before.

## Fault transparency

`include/continuity.hpp` stores per-ID first/latest timestamps, count, effect, detail port, active/resolved state and recovery attempted/accepted counts in fixed atomic RAM. Reads are bounded approximate diagnostic snapshots across atomic fields, not transactionally synchronized control feedback. `duration` is the elapsed span from first occurrence to now/latest resolution; recurrent gaps are included, so do not interpret it as accumulated active fault time. Timestamp differences use unsigned wrap. History is volatile across reboot.

The existing recorder emits bounded CONTINUITY lines once per second; the Brain adds an event ID/name/count/port row. Active global faults take precedence over later routine mode events; verified driver rearm clears the corresponding active global display state while retaining counts and first/latest history. Existing mode/fault/recovery/degraded labels remain. First and latest records stay accessible in the ledger independently of terminal delivery. Queue drops, truncated records and failed writes remain visible. If optional task creation fails, a specific ID identifies which task; a failed display/serial task cannot itself disable healthy driver control.

## Verification and limitations

Before edits, applicable full16-suite GCC matrix, rapid calibration and Optical suites passed. New tests compile actual function bodies extracted from the current robot_runtime.cpp and one monitor iteration with deterministic mock hardware. They cover failed/partial writes, left/right ordering, brake failure, unknown zero, bounded lock failure/no unowned give, pending stop, background contention, heartbeat expiry/wrap, controller/A/mode rejection, fresh-health recovery, quarantine isolation, all drive ports with bits2/8/16, thermal/current boundaries and mechanism electrical policy. New autonomous test uses the preserved fixture and actual executor to prove completed-score retention after a subsequent service failure. Host mocks do not prove actual firmware timing or I/O cancellation.

Post-edit evidence is under work/continuity-*.txt. The full/focused matrices retain exhaustive65,025 joystick pairs/65,365 assertions,138 offline checks,32 navigation checks, all16 calibration modes, logger1/9, lift/mechanism, heading variants, interlock, Phase6E.1,150 native guard scenarios/56,007 bounded pairs, authoring and four isolated native candidate suites. Optical tests preserve B/X priority, unconditional autonomous veto and the original395ms autonomous timed Toggle. Rapid tests cover queue saturation/contention, absent writer, guided/menu/session isolation and corrupted/missing/duplicate log processing. Retired-feature and bench recovery checks are separate.

The previously recorded Zig compiler cache failure and obsolete live-recovery fixture remain documented in the rapid report. They were not rerun or claimed passing. This audit uses the applicable GCC suites and the current retirement contract. Initial native compilation errors (installed task_t namespace and a diagnostic observation if/else insertion) and a test-fixture extraction issue were corrected; failed transcripts are retained. Successful final clean builds, hashes and warnings are collected separately below.

Known warning categories remain existing authorization uint8-to-bool narrowing, legacy executor navigate-switch warning, and existing test/native indentation warnings. No warning-free or physically qualified claim is made. SDK API blocking, actual stack headroom, CPU load, screen latency, motor fault persistence and field performance require robot access.

## Physical-risk checklist and operator instructions

1. Before any powered test, inspect P2/P3 motor/cartridge/ports/cables, power delivery and Brain/motor firmware; capture raw fault/flag/current/temperature readbacks. Confirm H-bridge fault2 is actually clear with valid independent readings. Do not mask or whitelist it. New powered manual entry will be rejected while it persists.
2. Inspect P14 if its historical flag remains. Lift/Toggle electrical protection now observes those flags and existing thermal/current limits. Repair the lift and confirm bottom/reference/sign, safe travel and physical scoring heights before mechanism motion.
3. With robot safely supported, prove A, controller loss/reconnect, field disable and zero acknowledgements stop both sides/mechanisms. Software cannot infer physical stop from an unconfirmed API result. Unknown output requires disable/power isolation and inspection.
4. Verify neutral rearm after heartbeat/write/read recovery and no nonzero command until neutral. Induce safe timing/load perturbations only under supervision; measure loop time, monitor age and recoveries without changing100ms watchdog to hide a failure.
5. Test disabled→autonomous→driver transitions and cancellation while native motion is queued/active. Measure worst-case drain and old-writer completion. A hang is a blocker; do not start a competing worker. Library join/timeout redesign requires separate evidence if reproduced.
6. Confirm mechanism quarantine leaves drive available only after both zeros and keeps failed mechanisms disabled. Independent healthy mechanism retention remains unqualified; do not assume claw command equals observed clamp.
7. Repeat log/display tests with terminal absent, stalled and saturated; measure CPU/stack high-water and Brain responsiveness under real drive and all new health reads. Optional tasks must not starve control. Capture dropped/error counters and compare physical voltage/stop state.
8. Continue the rapid calibration worksheet only after the above health blockers are cleared. All repaired-lift heights/gaps, swept clearances, loader positions, field frame and distance profiles remain unqualified. Distance application, Optical automation, full competition route and preload fallback approvals remain false.

Use the existing RAPID_CALIBRATION_OPERATOR_HANDOFF.md commands, with the additional preflight above. Use the clean calibration command shown below. The final multi-variant build leaves Interface2 in bin; always deliberately rebuild the intended selector before a later operator upload. No upload occurred during this task.

```powershell
Set-Location -LiteralPath 'C:\Users\vadla\Downloads\2474V-LemLib-2E'
.\tools\test_continuity.ps1
.\tools\test_pinnacle.ps1
.\tools\test_pinnacle_focused.ps1
.\tools\test_optical_toggle.ps1
.\tools\test_rapid_calibration.ps1
.\tools\test_phase6e1.ps1
.\tools\test_recovery_current.ps1
.\tools\build_pinnacle.ps1 -Clean -Interface 9 -Calibration 0 -Alliance 0
# Normal selectors, when appropriate:
.\tools\build_pinnacle.ps1 -Clean -Interface 8 -Calibration 0 -Alliance 1
.\tools\build_pinnacle.ps1 -Clean -Interface 8 -Calibration 0 -Alliance 2
```

## Changed files and rollback

Exact before/after SHA-256 inventory: work/continuity-changed-files.csv. Runtime changes: include/continuity.hpp; src/robot_runtime.cpp, driver_runtime.cpp, mechanisms_pros_adapter.cpp, main.cpp, motion_log.cpp, pinnacle_executor.cpp, telemetry_queue.cpp. Existing rapid RTOS mock gains the native task-handle conversion needed by the optional-task test. New tests/tools: continuity_runtime_test.cpp, continuity_autonomous_test.cpp, extract_continuity_runtime.cjs, test_continuity.ps1, audit_continuity.cjs, verify_continuity_preservation.ps1 and package_continuity.ps1. New audit CSV/Markdown, progress/operator supplement and evidence are included. No other robot source changes are authorized or required by this report.

Keep the original source backup and manifests. Roll back by extracting project.zip into a separate review directory and comparing its hashes before selectively restoring source. Do not overwrite the active workspace, old V8 backup or EZ-Template project. Restoring the old electrical-mask behavior would restore a documented protection defect and is not qualification to run flagged motors. Rebuild the deliberately chosen variant after any authorized restoration.

Package excludes Git/authentication metadata, compiler/cache directories, generated objects/test executables and unrelated recursive historical backups. It includes full src/include, required firmware/libraries, tools/tests/docs, current native variants/evidence, the rapid pre-edit source backup and the new continuity baseline backup. Per-file hashes and archive integrity are independently verified. Existing archive/checkpoint files remain unchanged.
Additional evidence details: the recovery-exhaustion test extracts the actual driver recovery branch and proves three accepted recoveries, neutral/policy resets, and termination on the fourth failing cycle. The score milestone is software-stage completion, not independent proof that a physical goal scored. Active critical events outrank routine mode events on the display; only verified driver rearm clears their active display state. First/latest/count history remains retained.

Archive-derived native evidence: work/continuity/native-disassembly.txt lines1754–1796 shows the actual request/cancel/flag mechanics; turnToHeading entry near96671 shows endMotion on the canceled path. These line numbers refer to the saved disassembly, not inferred upstream parity. The firmware and vendor hashes remain unchanged. The exact source inventory uses current file line numbers and was regenerated after final runtime changes.

For saved variants run tools/verify_continuity_variants.ps1 after building; this reuses the previously proven hash verifier without overwriting the rapid task's historical verification JSON. Work/continuity-changed-files.csv lists changed project sources and baseline artifacts; newly generated evidence coverage is additionally captured by the final PACKAGE_MANIFEST.csv.

Final entry-health correction: a rejected powered driver acquisition explicitly marks software health faulted, so the dashboard cannot label rejected electrical entry as ready. At entry/rearm only, while outputs are already confirmed zero, up to three fresh critical API-read attempts are allowed with10ms between failed reads. A valid electrical/thermal/current danger rejects immediately; no fault value is cached or fabricated and the100ms recovery lease remains checked before ownership is granted. Tests cover one transient entry read succeeding on the next fresh sample and a persistent read failing after exactly three attempts with no owner. This supplements the earlier immediate-stop/read-recovery matrix.

Monitor contention refinement: when its mechanism snapshot cannot be acquired, the monitor skips that snapshot and reaches its normal5ms delay only after the enclosing transition guard has been destroyed. It does not sleep holding transition_mutex. A deterministic delay hook asserts the transition mutex is released on that contention path; driver ownership remains unchanged. This prevents the observer itself from consuming the foreground5ms lock budget unnecessarily.

Native async scheduling boundary: the supplied compatibility turn source uses reference-capturing task closures followed by a10ms caller delay; archive disassembly shows stack-address arguments in the async closure setup. Delayed startup, native allocation failure and closure lifetime therefore require library-level and hardware scheduling qualification; this audit does not assert that a startup delay is a join or a proof of safe task lifetime. No library/firmware bytes were altered, and unqualified native competition dispatch remains locked.

Final build procedure uses the installed toolchain with `MAKEFLAGS=-j4` and the unchanged build_alliance_variants.ps1 wrapper (four sequential clean selector builds, parallel source compilation within each selector). A superseded compile-only process tree was stopped before this pass to avoid overlapping generated-bin writes; its partial transcript is not final build evidence. The final transcript is work/continuity-native-final.txt. Final runtime-test source SHA-256 values are in work/continuity/test-source-provenance.json; the verified test transcript is work/continuity-tests-final-verified.txt. No upload command is part of that pass.

Reachability clarification: even Interface8/9 driver entry invokes the zero-speed native drain barrier once odometry has started. Its normal fresh-driver call is not a powered autonomous route; the queued-motion deadlock hazard specifically requires prior native motion/queue activity (diagnostic/unlocked paths) or SDK/mutex failure. It is therefore a shared handoff dependency, while most scoring abort paths remain diagnostic or review-gated. The CSV labels drain_native as common entry rather than incorrectly excluding it with powered native route dispatch.

## Final verification — December 4, 2026

Final source is frozen. The actual-runtime/monitor/geometry/entry health/driver-budget failure-injection suite and score-retention test passed. Full applicable GCC16-suite matrix, focused/logger/menu/geometry suites, Optical variants/API/auto-veto, rapid recorder/analysis, Phase6E.1/native guard, exhaustive driver, interlock and current retired/bench suites passed. Test-source provenance hashes match the final runtime/header files.

All four final clean native PROS builds compiled and linked with exit0. Source and binary manifests match the current files for every variant:

| Variant | Interface | Hot text | Data | BSS |
|---|---|---|---|---|
| Red |8 / alliance1|41.89KB|3.64KB|46.07MB|
| Blue |8 / alliance2|41.89KB|3.64KB|46.07MB|
| Calibration |9 / alliance0|53.17KB|3.64KB|46.07MB|
| Existing diagnostic fallback |2 / alliance0|53.13KB|3.64KB|46.07MB|

These are split-linker section reports, not measured heap/stack headroom. Final bin holds Interface2; rebuild the intended selector before a deliberate later upload. Complete transcript: work/continuity-native-final.txt; per-variant source/binary hash manifests: work/alliance-artifacts/*/manifest.json; independent verification: work/continuity-variant-verification.json. Earlier/superseded passes and corrected development failures are retained as evidence but are not the final artifact identity.

The original928-entry backup and pre-edit801-entry rapid-source comparison passed, and protected V8/tuning/geometry/calibration/firmware hashes remain unchanged. No robot operation, upload or physical qualification occurred. The remaining electrical, repair, scheduling/SDK/drain and physical qualification blockers are the checklist above; no feasible owned-source implementation remains pending in this audit. The final ZIP contains the source, dependencies, both source/project backups, manifests, tests, scripts, reports and evidence. Archive verification JSON is supplied alongside the ZIP; the internal PACKAGE_MANIFEST.csv provides file coverage and content hashes.
