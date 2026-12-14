# Exact PowerShell commands

```powershell
Set-Location -LiteralPath 'C:\Users\vadla\Downloads\2474V-LemLib-2E'
$env:MAKEFLAGS='-j4'
.\tools\test_minimal_runtime.ps1
.\tools\build_pinnacle.ps1 -Clean -Interface 9 -Calibration 0 -Alliance 0
$pros = Join-Path $env:USERPROFILE 'AppData\Roaming\Code\User\globalStorage\sigbots.pros\install\pros-cli-windows\pros.exe'
```

When you deliberately choose to deploy, confirm slot3 is LemLib and does not contain the working EZ program. Upload without starting:

```powershell
& $pros upload --slot 3 --name 'ValkyrieCal9' --after none
& $pros terminal
```

No upload was executed by Codex. Interface9 remains standalone/calibration-only; field-connected powered driving/autonomous are still prohibited. Start manually with the robot safely supported and mechanisms secured; initialization retains its existing zero/home/claw setup.

While a motor fault is active, output must stop. After actual healthy feedback returns, release sticks and L1/L2/R1/DOWN/B/X, keep A clear and controller connected. The existing driver period automatically verifies zeros and three healthy checks before rearming. No program restart is required solely for a resolved motor fault. Historical H masks remain diagnostic.

For passive recording, disconnect field control, use `:free` Enter, then Space or released/new R2. Valid odometry and no motor owner permit passive operation even while health blocks power. An interrupted autonomous routine is never automatically resumed by this driver recovery.
