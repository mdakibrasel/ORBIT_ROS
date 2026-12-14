# Automated Research Evidence Capture

## Architecture

```text
Webots R2025a Supervisor
          |
  Supervisor.exportImage
          |
orbit_ros.nao.screenshot
     |              |
 screenshots/     metadata/
```

The capture module reuses the already-connected `WebotsNao.sup` Supervisor.
It never starts a second controller, changes the robot pose, or bypasses MCP
validation and `HumanoidGuard`. PNG files are validated using their signature
and IHDR dimensions before the JSON sidecar is written.

The installed Webots R2025a API was verified to expose
`Supervisor.exportImage`. No desktop-wide screen capture fallback is enabled:
capturing an unrelated window would not be acceptable research evidence.

## Evidence categories

Screenshots are stored under:

- `01_Webots_Environment`
- `02_System_Architecture`
- `03_Robot_Execution`
- `04_Task_Execution`
- `05_Safety_and_Recovery`
- `06_Benchmark_Results`
- `07_Isaac_Sim`

The Isaac Sim category is reserved for genuine Isaac Sim work. ORBIT does not
claim an Isaac Sim implementation.

## Commands

```powershell
# One current Webots frame
.\START_STOP_ORBIT.ps1 -Mode capture -Category 01_Webots_Environment -Scenario startup

# Periodic capture; Ctrl+C stops an unlimited run
.\START_STOP_ORBIT.ps1 -Mode evidence -Category 03_Robot_Execution -Scenario navigation -Interval 5

# Capture before and after a guarded MCP-equivalent tool call
.\START_STOP_ORBIT.ps1 -Mode evidence-task -Scenario kitchen `
  -Tool go_to_room -ArgsJson '{"room":"kitchen"}'

# Rebuild the non-destructive screenshot manifest
.\START_STOP_ORBIT.ps1 -Mode evidence-export

# Opt-in MetaTool lifecycle capture (plan, tool, safety, completion)
.\START_STOP_ORBIT.ps1 -Mode chat -AutoEvidence
```

The equivalent Python entry point is
`.\.venv\Scripts\python.exe tools\capture_evidence.py`.

MetaTool lifecycle capture is disabled by default. `-AutoEvidence` sets
`ORBIT_EVIDENCE_CAPTURE=1` for that process and reuses the active Webots
Supervisor; it does not create a second controller or bypass deterministic
safety checks.

## Metadata integrity

Each sidecar records the timestamp, scenario, instruction, tool, execution
status, pose when available, Webots simulation time when available, capture
method, image dimensions and source. Missing LLM provider/model values remain
`null`; they are never inferred.

The live command requires a running Webots world with the `orbit_nao`
external controller. If that controller cannot be acquired, the command
returns `NOT TESTED` and creates no live screenshot. Unit-test images are not
stored in `screenshots/` and are not research evidence.
