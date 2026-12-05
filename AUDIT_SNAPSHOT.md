# Current LemLib source snapshot — autonomous simplification audit

This branch preserves the actual current2474V-LemLib-2E working tree, including uncommitted development, as of2026-12-05. It does not install the historical V8 reconstruction or simplify any runtime. Parent commit:c4622a1a0ec8eb2d99ba3d8f962d376e3ebe4e0a. Production src/include/firmware/build configurations are copied byte-for-byte. The source project remains on its original branch with its original index and uncommitted changes; publication uses a separate local repository copy.

Start the implementation review in src/main.cpp, src/autons.cpp, src/robot_runtime.cpp and their headers. Current driver runtime/control, mechanism adapters, motor health, odometry/PID/hardware configuration and recorder/dashboard code are preserved, with all current tests/tools. Source is authoritative over historical prose.

For autonomous evidence, read docs/autonomous-regression/REPORT.md and docs/modeprobe-followup/REPORT.md. The live-mode failure is independently reproduced in the no-output probe:0->5->0, no autonomous callback. The prior three autonomous corrections remain. Do not infer a motor-policy or route change is needed merely from missing SDK autonomous state.

ModeProbe source is organized under diagnostics/mode-probe, with its original work/autonomous-regression/mode-probe path also retained so existing build scripts remain compatible. Both copies have the same application source. Neither is under production src/, so they are not part of the production build. diagnostics/historical-v8 contains findings/provenance, not an installed alternate production route. No compilation or robot upload was performed for this GitHub preservation task.

## Independent rebuild

Installed PROS4.2.1 and LemLib0.5.6 headers, patched/required firmware static libraries, linker scripts, Makefile/common.mk, project.pros, static assets and vendor compatibility sources are included. A fresh checkout can rebuild with a compatible Windows PROS CLI3.5.6 and ARM GNU toolchain (the existing evidence used14.3.1). Compiler executables and caches are deliberately not vendored. Install the normal PROS VS Code/toolchain prerequisite separately.

From the checkout root, the existing tools/build_pinnacle.ps1 supports the normal competition configuration:

    .\tools\build_pinnacle.ps1 -Clean -Interface 2 -Calibration 0 -Alliance 0

That command is documentation, not a build performed by this snapshot task. Other calibration/Red/Blue variants remain available through the existing scripts; see their parameters and current safety gates. Some host regression scripts expect a separately supplied Windows g++ in work/diagnostics/host-gcc/w64devkit/bin. Those compiler caches are excluded; host-test toolchain setup is an external prerequisite. No dependency install, source repair or test-expectation change is made to obtain this preservation commit.

Snapshot manifests record the exact production and selected project file hashes. Existing compilation/regression logs are retained as historical evidence; the known pre-existing driver-test assertion is not represented as a passing full suite.

## Significant exclusions

The complete local before-image includes everything, including .git, caches and old backups. The GitHub tip intentionally excludes .git administrative/authentication state, all local backups/ trees (including multi-GB complete-project ZIPs), bin/ and .d/ build outputs, variant .bin/.elf/.exe/.o files, host GCC/Zig toolchain caches, CLI pros-state, temporary/object/cache directories and unrelated archives. Small current root source-backup text files, existing archive/pre-simplification sources, tests, vendor sources and relevant work text/fixtures/logs remain included. Required firmware/*.a libraries are included deliberately; no blanket library ignore rule is used.

Potential credential/key filename classes are excluded and selected text is checked for common token/private-key patterns. No authentication configuration or full Git config is published. Standard compiler/library requirements remain external. Directory-level inventories and hash manifests distinguish copied current implementation from added audit documentation/diagnostic organization.
