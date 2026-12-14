# Exact commands — Interface9 and normal driver builds

PowerShell, using the installed VS Code PROS toolchain. No command below was used to upload by Codex.

```powershell
Set-Location -LiteralPath 'C:\Users\vadla\Downloads\2474V-LemLib-2E'
$env:MAKEFLAGS='-j4'
.\tools\test_urgent_driver.ps1
.\tools\build_pinnacle.ps1 -Clean -Interface 9 -Calibration 0 -Alliance 0
$pros = Join-Path $env:USERPROFILE 'AppData\Roaming\Code\User\globalStorage\sigbots.pros\install\pros-cli-windows\pros.exe'
```

Only if you deliberately choose to deploy the tested calibration build, confirm the connected Brain and that **slot3 is the LemLib slot and does not hold your working EZ program**. This uploads without starting the program:

```powershell
& $pros upload --slot 3 --name 'ValkyrieCal9' --after none
& $pros terminal
```

The upload command selects USB automatically; if multiple Brains/devices are attached, disconnect unintended devices or specify the correct port as supported by `& $pros upload --help`. Start manually only with the safe setup described in REPORT.md. This build will still refuse powered movement with persistent fault2. Passive recording uses `:free` Enter and Space/R2; no field connection, no motor owner and valid odometry are required.

Interface9 is **not** a competition program: powered field-connected driver and autonomous remain disabled. After hardware diagnosis and physical qualification, normal shared-code Red/Blue builds are:

```powershell
# Red normal driver/Interface8
.\tools\build_pinnacle.ps1 -Clean -Interface 8 -Calibration 0 -Alliance 1
# OR Blue normal driver/Interface8
.\tools\build_pinnacle.ps1 -Clean -Interface 8 -Calibration 0 -Alliance 2
```

Those normal variants were not rebuilt by this focused task. Rebuild and verify the deliberately chosen variant before upload; never upload a stale `bin` from a different build. Automatic Optical and unqualified autonomous protections remain unchanged. Do not use a normal variant as a workaround for an electrical fault. No upload is needed to inspect the source/test/build evidence.
