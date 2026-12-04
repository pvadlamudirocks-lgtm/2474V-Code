# Match continuity operator preflight — December 3, 2026

Read this before the rapid calibration handoff. It supersedes that handoff's earlier electrical-fault/driver-policy description. No upload or physical test has occurred.

**Persistent P2/P3 fault2 now blocks powered driver entry and native motion.** Installed PROS defines it as H-bridge driver fault. A previous software mask allowed it through; the audit corrected that omission. Do not clear, mask, whitelist or reduce voltage to evade it. Inspect motors/cartridges/cables/ports, power and firmware and obtain valid fault-free readbacks before powered testing. P14 H-bridge fault, if present, likewise blocks mechanisms; the old diagnostic exception is removed.

1. Repair/inspect lift and establish its actual bottom reference/sign. Existing P16 home procedure remains; no recovery re-zeros it. All repaired-lift measurements remain unqualified.
2. Choose a cleared, supported test setup; prove A, controller loss/reconnect, disabled transitions and zero/brake acknowledgements. Unknown output requires hardware isolation, not repeated drive attempts.
3. Confirm native drive-health readbacks on all four ports. New drive-only checks do not require healthy optional sensors, odometry or lift position. Mechanisms can be quarantined while drive remains available only after both lift and Toggle zero acknowledgements.
4. Start with neutral inputs. Output/read/heartbeat recovery requires fresh health and confirmed zeros, then neutral rearm. Three recovery cycles per driver period remain. A repeated failure or exhausted budget requires deliberate new mode entry/inspection.
5. Observe Brain fault/event ID, name, count and port. Critical active faults remain visible over routine mode events. CONTINUITY logs provide first/latest/count/span/effect/port and recovery attempted/accepted. RAM records survive terminal loss but not reboot. Preserve the raw terminal log.
6. Measure driver loop timing and native mode-transition drain under safe load. The100ms watchdog was not increased. If native cancellation/drain hangs, do not start another motor writer. Stop and preserve evidence.
7. Verify terminal absent/stalled, queue saturation and screen workload do not delay control. New health API calls and5ms foreground/0ms monitor acquisitions need real timing/stack qualification.
8. Once electrical and repair blockers are resolved, follow the existing rapid guided workflow and worksheet. Distance corrections, automatic Optical Toggle, unqualified field/preload routes and competition loader-clear signaling stay locked.

```powershell
Set-Location -LiteralPath 'C:\Users\vadla\Downloads\2474V-LemLib-2E'
.\tools\build_pinnacle.ps1 -Clean -Interface 9 -Calibration 0 -Alliance 0
# Red normal codebase / Blue normal codebase (autonomous qualification remains locked):
.\tools\build_pinnacle.ps1 -Clean -Interface 8 -Calibration 0 -Alliance 1
.\tools\build_pinnacle.ps1 -Clean -Interface 8 -Calibration 0 -Alliance 2
# All four evidence variants, no upload:
.\tools\build_alliance_variants.ps1
```

The all-variant script leaves Interface2 diagnostic binaries in bin. Rebuild the intended selector before any later deliberate operator upload. Upload/terminal recording/analysis syntax is in docs/RAPID_CALIBRATION_OPERATOR_HANDOFF.md; no upload command was executed by this task. Do not treat Interface2 as a qualified competition fallback.

Physical acceptance must establish repaired lift heights, actual scoring/loader/retreat/turn clearances, commanded-versus-observed claw behavior, field survey and sensor performance. No offline pass qualifies those measurements or proves100% reliability.