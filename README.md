# Post-competition source preservation — 2026-12-13

Repository: https://github.com/pvadlamudirocks-lgtm/2474V-Code

This is a preservation snapshot, not a development change, new build, upload or deployment qualification. All authored project files were copied byte-for-byte. Source variants are intentionally independent.

## Baseline and provenance

The engineering baseline is the local 2474V-Competition-EXP-SLOT8 tree at local commit 6c977aefd4aa63605ff065aaf7db20285e0816cc, branch slot8-batch2b-continuous-20261212, clean at capture. It preserves three explicit profiles: segmented match preload fallback, aggressive linear preload plus Stack 1 development, and continuous preload candidate with a 15-second match budget. This choice does not establish the program on any Brain slot. Later competition-day route variants are preserved independently on post-competition-variants-2026-12-13. No variant was merged into another.

The pre-existing 2474V-LemLib-2E tree has HEAD a089a41e4484e2c6c2f91ec6d539a32005cc82be and uncommitted/untracked changes. Its snapshot includes the current files, not merely HEAD. Competition-Final and Driver-Skills each still match all 791 files of their frozen Dec12 counterparts. Left RED/BLUE/RED_BACKUP share the same src/include content but have distinct binaries/build evidence. Right RED PLUS1 and BLUE FINAL likewise share source content while alliance flags and hot binaries differ. Never infer deployment or equivalence from timestamps or source filenames alone.

## Dependencies and rebuild limits

Installed metadata identifies PROS kernel 4.2.1, LemLib 0.5.6 and liblvgl 9.2.0 for the principal projects. Actual source headers, installed static libraries, linker scripts, Makefile/common.mk and project.pros are included. The modified firmware/LemLib.a is retained exactly; the baseline SHA-256 is 02b95c0657a22a699e776817674ed9bb8f90728d4e4ef91115be893ac7c72043. Do not replace it with a freshly installed stock library. No Git LFS pointer was found in the publication snapshots.

Template manifests mention four files already absent in most original projects: include/lemlib/README.md, VERSION, LICENSE, and static/example.txt. The legacy 2E tree has the example but lacks those three metadata/documentation files. These were not excluded by synchronization and are not compiled inputs. See preservation/DEPENDENCY_COVERAGE.json. No dependency installation or repair was performed.

A compatible Windows PROS CLI/ARM toolchain and external host compiler are not bundled. Existing tools retain their original path guards, absolute local paths and historical Git-ref expectations. A clone is not automatically a valid target for guarded upload/build helpers; do not run an installer or upload helper merely to inspect this snapshot. Some host regression suites require the original local Git history/tags and host GCC, retained in local recovery but not imported into this new snapshot history. All existing test source/scripts are present. No compilation or runtime regression was executed during this preservation task.

## Verification and exclusions

Root .gitattributes uses '* -text' and synchronization uses core.autocrlf=false: raw CRLF/LF bytes are preserved, with no intentional line-ending normalization. File SHA-256 manifests provide raw and LF-normalized digests so comparisons remain explicit. Publication was scanned for credential patterns, LFS pointers and GitHub-size violations. This automated scan is evidence of the checks performed, not a guarantee against every possible sensitive string.

Full local recovery directories preserve existing bin/, work/, .d/, checkpoints, backups and Git metadata, including binaries, caches and historical archives. These generated/recovery artifacts are intentionally excluded from GitHub. No files under src/, include/, firmware/, static/, vendor/, tools/ or tests/ were excluded by the publication filter. Original competition-day terminal logs remain local; only hashes and deployment-confidence conclusions are published. Original projects and Brain slots were not changed.

## Slot evidence — historical, not a fresh Brain readback

| Slot | Available evidence | Remaining uncertainty |
|---|---|---|
| 1 | Original RED match upload/user operation; later LEFT-PRELOAD-ONLY build exists | Latest left upload failed COM3; retry success not captured |
| 2 | Original BLUE match upload/user operation; later left source/binary exists | Latest left upload not established |
| 3 | Skills18 original source ZIP recovered | Build/upload/physical success not established |
| 4 | Historical Driver Skills/Blue practice intent | Installed identity unknown |
| 5 | Handoff reports RED RIGHT PLUS1 upload and physical log | No fresh flash readback |
| 6 | BLUE RIGHT build exists; first upload failed aa55 | Retry success not captured |
| 7 | Right Stack recorder physical telemetry; later Full/StackNeutral candidates | Latest candidate deployment not established |
| 8 | Slot8 development and earlier RightNeutral sources; later StackNeutral installer | Latest requested program not proven installed |

StackNeutral Slot7/8 packages are installer-only evidence; they were not run to manufacture a new project. Skills18 was recovered from the existing Dec13 handoff ZIP and was not built or uploaded. Source equivalence is not physical qualification.

## Layout

programs/ holds 16 independently preserved project snapshots, not a combined production tree. RED_BACKUP is retained as historical evidence even though its source matches final RED. modefix-parent-material/ retains parent-level tools/tests and reports; these helpers retain original directory assumptions. installer-only/ holds exact recovered LeftPreload and RightStackNeutral installers and readmes; do not execute them during inspection. Each project retains its own configuration and dependencies.
