# MCP Server

## Overview

`orbit_mcp_server.py` exposes the NAO humanoid session through newline-delimited
JSON-RPC over stdio.

Supported live target:

```text
Webots R2027a
webots/worlds/orbit_house.wbt
tcp://127.0.0.1:21235/orbit_nao   (default; WEBOTS_CONTROLLER_URL or .orbit_runtime.json can name another port)
```

The MCP process is the single external controller. There is no relay and no port
`1240`.

## Start

### VS Code

1. Open the repository in VS Code.
2. Start `orbit-nao-webots` from `.vscode/mcp.json`.
3. Open Agent mode.

### Terminal

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\START_STOP_ORBIT.ps1 -Mode hold
```

Use only one controller owner at a time: VS Code MCP, hold mode, a live
benchmark or all-tool live coverage.

## Execution path

```text
MCP tools/call
  -> HumanoidMcpServer
  -> argument and precondition validation
  -> HumanoidGuard
  -> HumanoidSession
  -> WebotsNao
  -> live pose read-back
  -> JSON result
```

## Result contract

Robot tools return:

- `ok`
- `rejected`
- `vetoed`
- `failed`
- `error`

Session tools provide status, diagnostics, memory, planning, evidence,
camera and research operations without directly moving the robot.

## Important tools

- `connection_status`
- `get_pose`
- `get_status`
- `go_to_room`
- `go_to_object`
- `look_at_point`
- `room_snapshot`
- `stop_robot`
- `load_scene`
- `validate_plan`
- `execute_plan`
- `capture_evidence`
- `benchmark_compare`

The complete registry is documented in [MCP_TOOLS.md](MCP_TOOLS.md).

## Connection loss

A detected Webots connection loss is returned as an MCP error. The interrupted
action is not replayed automatically. Recovery requires a new process and an
explicit `load_scene` before motion.
