# MCP Tool Reference

The current registry contains **83 tools**:

- 39 robot and humanoid tools
- 44 session, planning, diagnostics, research and evidence tools

Counts are generated from `HUMANOID_TOOLS` and `H_SESSION_TOOLS`.
Use `get_capabilities` for live argument ranges and `tools/list` for the exact
MCP schema.

## Robot tools

### Movement and navigation

| Tool | Purpose |
|---|---|
| `walk_forward`, `walk_backward`, `turn`, `side_step` | Primitive motion |
| `go_to` | Navigate to an x/y point |
| `go_to_room` | Navigate to a room |
| `go_to_object` | Approach and face a named object |
| `turn_to_object` | Face a named object without walking |
| `look_at_point` | Turn toward an exact point |
| `safe_home` | Return to the session start position |
| `return_to_start` | Return to the scene start |
| `tour_house` | Visit the house rooms |
| `patrol_rooms` | Visit rooms and collect observations |

### Perception and sensing

| Tool | Purpose |
|---|---|
| `get_pose` | Live position and orientation |
| `describe_view` | Map-based visible objects |
| `look` | NAO camera image in Webots |
| `look_around` | Full-circle visual scan |
| `scan_obstacles` | Map and sonar obstacle scan |
| `room_snapshot` | Pose, visible objects and obstacle scan for a room |
| `search_visible_object` | Find a named object in the current view |
| `motion_accuracy` | Turn error and walking drift |
| `verify_task` | Verify the last task from independent checks |
| `motion_stop_status` | Stop, fall and last-veto status |

### Gestures and human interaction

| Tool | Purpose |
|---|---|
| `wave` | Hand-wave motion |
| `greet` | Hand-wave greeting |
| `join_tv_watching` | Approach the sofa-side TV position |
| `human_await` | Stop and enter a bounded wait state |
| `speak_status` | Prepare status text for an external speech adapter |

### Cleaning

| Tool | Purpose |
|---|---|
| `clean` | Single brush pass |
| `clean_direction` | Brush while moving |
| `clean_room` | Navigate and sweep a room |
| `clean_corners` | Sweep reachable corners |
| `clean_house` | Sweep the house |
| `clean_status`, `pause_cleaning`, `resume_cleaning` | Cleaning state control |
| `verify_cleaning` | Check brush position and estimated coverage |

### Planning and recovery

| Tool | Purpose |
|---|---|
| `plan_tasks` | Plan a route without moving |
| `run_plan` | Execute an ordered guarded plan |
| `stand_up` | Restore standing position after a fall |
| `stop_robot` | Latch all motion |
| `start_task` | Start a robot motion/macro asynchronously and return a task ID |
| `get_task_status` | Poll task state, latest motion/pose progress and final result |
| `cancel_task` | Request stop at the next safe motion boundary |
| `resume_task` | Clear the stop latch; does not replay the cancelled task |

### Asynchronous action execution

Use `start_task` for long navigation, planning or cleaning calls. It accepts a
robot motion/macro/effector tool or the guarded `execute_plan` /
`plan_and_execute` tool and its arguments, returns a `task_id` immediately,
and runs one task at a time. Poll `get_task_status` with that ID for the last
completed motion, pose and final tool result. While a task is active, other
robot and session tools return `busy`; status polling and cancellation remain
available.

During an asynchronous task, `cancel_task` and `stop_robot` request
cooperative cancellation at the next safe motion boundary; an in-flight
Webots motion may finish first. After cancellation completes, `resume_task`
clears the stop latch without replaying the action. A standalone `stop_robot`
retains its legacy behavior and requires `load_scene` to resume. Existing
direct robot tools remain synchronous for compatibility and may still exceed a
client timeout. If a direct call times out, do not retry it blindly—the robot
may still be moving.

The asynchronous API was live-verified on Webots on 2026-11-25: a
`go_to_room(living_room)` task was accepted immediately, completed in 170.4
seconds, and passed independent `verify_task` checks (upright and 0.27 m from
the goal). Evidence:
`results_live/async-navigation-live-verification_20261125T023310Z/evidence.json`.

## Session tools

### Connection and diagnostics

- `list_scenes`
- `load_scene`
- `house_info`
- `get_status`
- `get_map`
- `get_capabilities`
- `connection_status`
- `system_diagnostics`
- `get_robot_health`
- `robot_diagnostics`
- `debug_view`
- `camera`

### Safety and planning

- `set_no_go_zone`
- `validate_plan`
- `preview_task`
- `execute_plan`
- `plan_and_execute`

`plan_and_execute` and `execute_plan` accept optional `provider` and `model`
overrides. In `tools/run_experiment.py`, a manifest with
`planner.mode: "closed_loop"` and an instruction but no explicit action list
dispatches `plan_and_execute` through the humanoid MCP server.

### Memory

- `recall_memory`
- `task_memory`

### Specialist coordination

- `coordinate_agents` — advisory specialist context by default; with
  `execute=true`, executes only the single recommended action through
  `HumanoidSession.robot_call` and the deterministic `HumanoidGuard`.

### Evidence and research

- `capture_evidence`
- `spatial_evidence`
- `task_certificate`
- `replay_export`
- `export_session_report`
- `benchmark_compare`
- `validate_evidence`
- `mark_landmark`
- `relocalize_robot`
- `search_github`

`capture_evidence` accepts optional `experiment_id`, `provider`, and `model`.
It generates an experiment ID when omitted and writes the ID and provider
identity into the screenshot metadata sidecar.
- `search_arxiv`
- `search_crossref`
- `generate_research_report`

## Result contract

Robot calls return one of:

- `ok`: action completed
- `rejected`: arguments or preconditions rejected
- `vetoed`: safety guard prevented motion
- `failed`: motion was attempted but did not complete
- `error`: transport or simulator failure

Anything other than `ok` is returned to MCP clients as an error result.
