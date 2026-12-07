# MCP Tool Reference

The current registry contains **103 tools**:

- 59 robot and humanoid tools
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
| `go_to_station` | Walk to the NAO home station and park on its ring (living room, east wall) |
| `dock_status` | Home dock state, simulated battery level, docked or not |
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
| `detect_objects` | Image-based object detection on the NAO camera |
| `get_joint_positions` | Measured joint angles and limits |

### Gestures and human interaction

| Tool | Purpose |
|---|---|
| `wave` | Hand-wave motion |
| `greet` | Hand-wave greeting |
| `join_tv_watching` | Approach the sofa-side TV position |
| `human_await` | Stop and enter a bounded wait state |
| `speak_status` | Prepare status text for an external speech adapter |

### Whole-body motion

| Tool | Purpose |
|---|---|
| `dance` | 12 s dance: arms, head, knee bounces and hip sway, feet planted; balance-monitored, ends standing |
| `tai_chi` | Cyberbotics' 50 s recorded tai chi as one continuous motion; balance-monitored, ends standing |
| `sit_down` | Crouch/rest sit (knees fully bent, balance-checked); standing actions are refused until `stand_up`. Live: 3.2 s, CoM margin 5.8 cm, tilt 0.1° |
| `lie_down` | **Experimental** (`experimental=true`): crouch, roll back, lie on the back. Live: reaches the back reliably; getting up from the back is **not** solved yet |
| `stand_up` | Real motions from the measured posture. Live-verified from the crouch (stands in ~1 s sim). From the back or front it attempts a get-up and reports failure honestly when the body is still down |

All routines check the motors' real position and velocity limits before moving, and watch the
centre of mass against the support polygon of the loaded feet, torso tilt and joint tracking while
moving; a violation freezes the body and returns it to its start pose.

### Tables and objects (Webots)

| Tool | Purpose |
|---|---|
| `go_to_table` | Walk to the front of a numbered table and face it |
| `visit_tables` | Walk to tables in any order with repeats, e.g. `route=[1, 3, 1, 4, 1, 2, 1]` |
| `choose_box_colour` | Find a box of any colour on a table with the NAO camera |
| `transfer_chocolate_box` | Pick a box up and place it on a free slot of another table (experimental) |
| `return_chocolate_box` | Put a box back at its remembered original position, only if free (experimental) |
| `object_locations` | Measured vs remembered box positions (original, previous, current, destination table); free and occupied slots per table |
| `recover_missing_boxes` | Check one table for missing boxes (measured position **and** the robot's camera picture must agree), fetch each from the table it really stands on and put it back on its original position or the nearest free slot there (experimental) |

### Joint-level control (experimental)

| Tool | Purpose |
|---|---|
| `smooth_motion` | Play a recorded motion with smooth blending |
| `move_joints` | Guarded joint trajectory to target angles |
| `reach_point` | Right-arm reach to a point |
| `test_grasp` | Grasp test on a temporary prop |
| `set_led` | Set chest, eye, ear or foot LEDs |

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
| `stand_up` | Stand up / get up with real motions from sitting, lying or a fall (no teleport) |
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
- `camera`: display view of the Webots window. Modes `follow` (tracks the robot, keeps it left of the
  device overlays), `overview`, `closeup`, `target`, `human`, `demo`, `reset`, `zoom` (`zoom: "in"|"out"|factor`, optional
  `at: [x, y, z]` keeps that point under the cursor) and `free` (ORBIT stops moving the view; the Webots
  mouse controls pan with a right drag, rotate with a left drag and zoom with the wheel). `follow` returns
  to tracking. Live check: `tools/live/camera_free_live.py`.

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
