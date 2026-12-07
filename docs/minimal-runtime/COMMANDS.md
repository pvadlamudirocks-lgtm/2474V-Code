# Exact PowerShell commands

```powershell
Set-Location -LiteralPath 'C:\Users\vadla\Downloads\2474V-LemLib-2E'
$env:MAKEFLAGS='-j4'
.\tools\test_minimal_runtime.ps1
.\tools\build_pinnacle.ps1 -Clean -Interface 9 -Calibration 0 -Alliance 0
$pros = Join-Path $env:USERPROFILE 'AppData\Roaming\Code\User\globalStorage\sigbots.pros\install\pros-cli-windows\pros.exe'
```

Only when you choose to upload, verify that slot3 is the LemLib slot and does not contain the working EZ program. This command uploads without starting the program:

```powershell
& $pros upload --slot 3 --name 'ValkyrieCal9' --after none
& $pros terminal
```

No upload was performed by Codex. Start manually with the robot supported and mechanisms secured; initialization retains existing zero/home/claw setup. For passive recording: no field connection, no motor owner, valid odometry, `:free` Enter, then Space or released/new R2. Confirm `PASSIVE_NO_OUTPUT` in the log. Persistent electrical reports still block powered driving.

Interface9 intentionally rejects field-connected powered control and all powered autonomous. Normal competition variants use Interface8 after hardware repair/qualification:

```powershell
# Choose ONE; not compiled by this focused calibration-only task.
.\tools\build_pinnacle.ps1 -Clean -Interface 8 -Calibration 0 -Alliance 1 # Red
.\tools\build_pinnacle.ps1 -Clean -Interface 8 -Calibration 0 -Alliance 2 # Blue
```

Rebuild the deliberately selected variant before uploading it; do not upload stale bin contents. Do not select Interface8 to evade an electrical report. Existing automatic Optical, distance-correction and autonomous qualification gates remain unchanged. Full remaining block conditions and fault diagnosis are in REPORT.md.
