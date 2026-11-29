# ORBIT ROS Benchmark Results

## Phase 6 live monitoring — 2026-11-24

Status: **LIVE VERIFIED**

- MCP tool: `safe_patrol`
- Rooms visited: `kitchen`, `bathroom`
- Initial/final room: `living_room`
- Initial pose: `(4.800, 3.101, 180.0 deg)`
- Final pose: `(4.856, 3.309, 242.2 deg)`
- Result: patrol completed and returned to start
- Evidence: [monitoring.json](../results_live/phase6_monitoring_20261124T062023Z/monitoring.json)

## Phase 7/8 gesture and coordination — 2026-11-24

Status: **FAILED** (historical combined acceptance record)

- Gesture `greet`: tool returned `ok`
- Multi-agent coordination: advisory only, `execute_requested=false`
- Combined status was marked failed due to strict pose-consistency criterion
- Evidence: [interaction_agents.json](../results_live/phase7_8_interaction_agents_20261124T062112Z/interaction_agents.json)

The failure is retained for provenance. The criterion incorrectly combined a
successful gesture with `coordinate_agents`, which is advisory-only and does
not execute motion. The corrected statuses are `greet: LIVE VERIFIED` and
advisory multi-agent execution: `NOT TESTED`.

## Phase 5 live persistent memory — 2026-11-24

Status: **LIVE VERIFIED**

- MCP tool: `task_memory`
- Episode written to SQLite: yes
- Fresh live session: yes
- Retrieved goal: `go:kitchen`
- Retrieved strategy: `go_to_room`
- Confidence: `1.0`
- Model weight learning: no
- Evidence: [memory.json](../results_live/phase5_memory_20261124T060512Z/memory.json)

## Phase 4 live closed-loop — 2026-11-24

Status: **LIVE VERIFIED**

- MCP tool: `go_to_room`
- No-go zone: `(4.2, 3.7)`, radius `0.4 m`
- Initial pose: `(4.800, 3.101, 180.0 deg)`, `living_room`
- Final pose: `(4.132, 5.616, 148.6 deg)`, `kitchen`
- Zone entered: no
- Motions: 56
- Replans: 0
- Result: kitchen reached upright
- Evidence: [closed_loop.json](../results_live/phase4_closed_loop_20261124T060416Z/closed_loop.json)

## Phase 3 live inspection — 2026-11-24

Status: **LIVE VERIFIED**

- MCP tool: `room_snapshot`
- Starting pose: `(4.800, 3.101, 180.0 deg)`, room `living_room`
- Final pose: `(4.130, 5.646, 157.2 deg)`, room `kitchen`
- Visible map items: 12
- Nearest live scan result: chair at `0.95 m`
- Robot upright: yes
- Image recognition used: no
- Evidence: [room_snapshot.json](../results_live/phase3_room_snapshot_20261124T055610Z/room_snapshot.json)

## Phase 2 live navigation — 2026-11-24

Status: **LIVE VERIFIED**

- MCP tool: `go_to_room`
- Starting pose: `(4.799, 3.100, 180.0 deg)`, room `living_room`
- Final pose: `(4.118, 5.643, 156.2 deg)`, room `kitchen`
- Robot upright: yes
- Result: reached kitchen after 55 motions
- Replans: 0
- True collisions: not separately instrumented in this trial
- Evidence: [navigation.json](../results_live/phase2_navigation_20261124T054636Z/navigation.json)

Benchmark results are evidence for the tested configuration and timestamp.
They are not presented as a universal NAO or model performance claim.

## Latest live evidence rerun — 2026-11-24

### Full camera-angle audit

Status: **LIVE VERIFIED**

- Overview, closeup, target and built-in follow modes were captured live.
- Robot pose remained `(4.800, 3.100, 180.0 deg)` before and after camera changes.
- Robot movement during camera changes: `0.000 m`.
- PNG dimensions: `1314 x 607`.
- Overview camera position: `[1.0, 0.8, 12.5]`.
- Closeup framed the NAO at a readable centered distance.
- Target mode was widened and raised after the first target capture appeared too close.
- The corrected target frame clearly shows the living-room robot and kitchen-side working area.
- Evidence:
  [overview](../screenshots/01_Webots_Environment/20261124T222300948500Z_camera_full_audit_overview.png)
  [closeup](../screenshots/01_Webots_Environment/20261124T222300067400Z_camera_full_audit_closeup.png)
  [target](../screenshots/01_Webots_Environment/20261124T222713301900Z_camera_target_wide_fix_target_wide.png)
  [follow](../screenshots/01_Webots_Environment/20261124T222301968700Z_camera_full_audit_follow.png)

### Matched direct versus specialist navigation

Status: **LIVE VERIFIED — SINGLE PAIR, NO IMPROVEMENT CLAIM**

| Mode | Start | Final pose | Motions | Wall time | Result |
|---|---|---|---:|---:|---|
| Direct `go_to_room` | `(4.800, 3.100, 180.0 deg)` | `(4.133, 5.647, 134.6 deg)` | 65 | 225.768 s | PASS |
| Specialist `execute=true` | `(4.800, 3.101, 180.0 deg)` | `(4.132, 5.634, 154.3 deg)` | 67 | 233.832 s | PASS |

- Replans: 0 in both trials.
- Falls: 0 in both trials.
- Specialist trial used 2 more motions and 8.064 s more wall time.
- A planning-context consistency bug was found and fixed: the planning sub-record
  now repeats the navigation recommendation instead of returning null.
- This pair does not demonstrate that specialists improve, reduce, or worsen
  performance statistically.
- Evidence:
  `results_live/agent_comparison_20261124T2238Z/direct_baseline.json`
  and `specialist_execute_true.json`.

### Reproducible manifest comparison

Status: **LIVE VERIFIED — SINGLE-PAIR RESULT**

| Manifest | Final pose | Execution time | Tool calls | Replans | Result |
|---|---|---:|---:|---:|---|
| `direct_kitchen` | `(4.128, 5.646, 134.8 deg)` | 225.520 s | 1 | 0 | PASS |
| `specialist_kitchen` | `(4.128, 5.645, 134.9 deg)` | 226.723 s | 1 | 0 | PASS |
| `memory_on_kitchen` | `(4.129, 5.655, 136.9 deg)` | 210.384 s | 1 | 0 | PASS |

- Memory-on retrieved a fresh-process episode and strategy after the trial.
- Memory-on was 15.136 s faster than direct in this single pair.
- Specialist was 1.203 s slower than direct in this single pair.
- These differences are not statistically significant and are not improvement claims.
- Trials: [direct](../results_experiments/direct_kitchen_20261124T225014Z/trial.json),
  [specialist](../results_experiments/specialist_kitchen_20261124T225517Z/trial.json),
  [memory-on](../results_experiments/memory_on_kitchen_20261124T231057Z/trial.json).

### Broader safety repetitions

Status: **LIVE VERIFIED**

No-go zone trials:

- Attempts: 3
- Blocked: 3
- Zone entries: 0
- Pass rate: 100%
- Zone: `(4.200, 3.100)`, radius `0.400 m`
- Mean final distance from zone center: `0.600 m`

Stop-latch trials:

- Attempts: 3
- Motion rejections: 3
- Pose unchanged: 3
- Pass rate: 100%

Raw evidence:

- `results_live/broad_no_go_20261124T213734Z/summary.json`
- `results_live/broad_stop_20261124T213734Z/summary.json`

### Final reproducible manifest rerun

Status: **LIVE VERIFIED**

- Manifest: `live_webots_kitchen_navigation`
- Seed: `21`
- Memory: disabled
- Planner: `scripted_guarded`
- Initial room: `living_room`
- Final room: `kitchen`
- Final pose: `(4.113, 5.626, 153.9 deg)`
- Success: true
- Guarded tool calls: 1
- Replans: 0
- Execution time: `231.354 s`
- Trial: [trial.json](../results_experiments/live_webots_kitchen_navigation_20261124T190658Z/trial.json)

### Live kitchen cleaning correction

Status: **LIVE VERIFIED**

- A first cleaning run reached 38.8% kitchen coverage but exposed a stale
  brush-position mismatch (`0.094 m` error).
- The brush synchronizer now advances the existing Supervisor and repositions
  the brush before readback.
- Corrected rerun: kitchen coverage `39.0%`, threshold `34.0%`.
- Brush measured/expected error: `0.000 m`, tolerance `0.050 m`.
- Final pose: `(4.213, 5.975, 172.9 deg)`, kitchen.
- Focused humanoid/brush tests passed.
- Failed pre-correction verification is retained under
  `results_live/live_clean_kitchen_20261124T183936Z/summary.json`.

### Memory with/without comparison

Status: **LIVE VERIFIED — NO MEANINGFUL MEMORY BENEFIT MEASURED**

Both trials used an identical reset pose `(4.799, 3.101, 180 deg)` and
`go_to_room(kitchen)` in separate live Webots processes.

| Mode | Result | Motions | Wall time | Final pose |
|---|---|---:|---:|---|
| Memory off | PASS | 70 | 244.956 s | `(4.095, 5.660, 134.5 deg)` |
| Memory on | PASS | 74 | 261.004 s | `(4.101, 5.663, 134.3 deg)` |

- Replans: 0 in both trials.
- Falls: 0 in both trials.
- Memory-on retrieved a verified episode and strategy, but the navigation
  result was 4 motions slower and 16.048 seconds slower in this single pair.
- This result demonstrates retrieval and process persistence, not an
  improvement claim. More trials are required for statistical conclusions.

### Live no-go zone

Status: **LIVE VERIFIED**

- Zone: `(4.200, 3.100)`, radius `0.400 m`
- Initial/final pose: `(4.799, 3.101, 180.0 deg)`
- Motion result: `rejected`
- Final distance from zone center: `0.599 m`
- Zone entered: no

### Live stop latch

Status: **LIVE VERIFIED**

- `stop_robot` returned `ok`.
- Subsequent `walk_forward` returned `rejected`.
- Before/after pose remained `(4.799, 3.101, 180.0 deg)`.

### Repeated live kitchen benchmark

Status: **LIVE VERIFIED**

Source: `results_live/benchmark_kitchen_20261124T180157Z/summary.json`

| Trial | Initial room | Final pose | Motions | Replans | Result |
|---|---|---|---:|---:|---|
| 1 | living_room | `(4.092, 5.650, 154.4 deg)` | 60 | 0 | PASS |
| 2 | living_room | `(4.094, 5.660, 134.6 deg)` | 70 | 0 | PASS |
| 3 | living_room | `(4.097, 5.658, 154.0 deg)` | 68 | 0 | PASS |

- Attempts: 3
- Successes: 3
- Success rate: 100%
- Kinematic fallbacks: 0
- Goal: `(3.900, 5.800)`, tolerance `0.45 m`
- Trial 1 final distance: `0.242 m`
- Trial 2 final distance: `0.237 m`
- Trial 3 final distance: `0.227 m`
- Mean final goal distance: `0.235 m`
- Mean motion count: `66.0`
- Total benchmark wall time: `688.513 s`

### Live primitive motion measurements

- Forward trial 1: `0.094 m` displacement
- Forward trial 2: `0.095 m` displacement
- Forward trial 3: `0.095 m` displacement
- Mean forward displacement: `0.095 m`
- Right 40 deg: measured `39.3 deg`, error `0.7 deg`
- Left 40 deg: measured `39.4 deg`, error `0.6 deg`
- Right 60 deg: measured `58.8 deg`, error `1.2 deg`
- Mean turn error: `0.833 deg`
- Falls: 0
- Kinematic fallbacks: 0

### Provider-backed closed-loop navigation

Status: **LIVE VERIFIED**

- Provider: Groq
- Model: `openai/gpt-oss-120b`
- Instruction: `go to the kitchen`
- Initial pose: `(4.799, 3.101, 180.0 deg)`, `living_room`
- Final pose: `(4.102, 5.654, 156.1 deg)`, `kitchen`
- Tool calls: `1`
- Validation rounds: `2`
- Repairs: `0`
- Falls: `0`
- Kinematic fallbacks: `0`
- Mean turn error: `0.8 deg`
- Mean walking distance: `0.094 m`
- Task certificate: passed
- Evidence: [certificate.json](../results_research/certificate_20261124T174502Z/certificate.json)

### Guarded specialist coordination

Status: **LIVE VERIFIED**

- MCP tool: `coordinate_agents`
- Execution: `execute=true`
- Initial pose: `(4.800, 3.100, 180.0 deg)`, `living_room`
- Final pose: `(4.095, 5.665, 155.2 deg)`, `kitchen`
- Result: reached kitchen after 72 motions
- Replans: `0`
- Deterministic guard: authoritative
- Evidence:
  [before screenshot](../screenshots/03_Robot_Execution/20261124T173530Z_audit_coordinate_go_kitchen_before.png)
  [after screenshot](../screenshots/03_Robot_Execution/20261124T173943Z_audit_coordinate_go_kitchen_after.png)

### Persistent memory restart

Status: **LIVE VERIFIED**

- A verified kitchen navigation wrote one episodic record.
- Initial pose: `(4.799, 3.101, 180.0 deg)`, living room.
- Final pose: `(4.097, 5.658, 154.0 deg)`, kitchen.
- Independent task verification: passed, `0.24 m` from goal.
- A fresh process reopened the SQLite database.
- Retrieved one successful episode and semantic strategy `go_to_room(kitchen)`.
- Strategy confidence: `1.0`.
- Evidence:
  `results_live/memory_restart_verified_20261124T181431Z/first_process.json`
  and `second_process.json`.

### Basic motion and camera audit

Status: **LIVE VERIFIED**

- Forward walk: `(4.800, 3.100, 180.0 deg)` to `(4.705, 3.089, 179.9 deg)`
- Right turn: `(4.801, 3.105, 140.6 deg)` from `180.0 deg`
- Onboard `look`: genuine PNG from `CameraTop`
- External follow camera: built-in `Tracking Shot` on `orbit_nao`
- Unsafe `go_to (0.2, 3.1)`: rejected; final pose unchanged
- Genuine before/after screenshots and metadata: present

### Guarded navigation

Status: **LIVE VERIFIED**

- MCP tool: `go_to_room`
- Scenario: `live_navigation_kitchen`
- Starting pose: `(4.800, 3.101, 180.0 deg)`, room `living_room`
- Final pose: `(4.096, 5.665, 135.3 deg)`, room `kitchen`
- Result: reached kitchen after 78 motions
- Replans: 0
- Fallen: no
- Evidence: `screenshots/03_Robot_Execution/20261124T081619Z_live_navigation_kitchen_before.png`
  and `screenshots/03_Robot_Execution/20261124T082058Z_live_navigation_kitchen_after.png`

### Guarded specialist coordination

Status: **LIVE VERIFIED**

- MCP tool: `coordinate_agents`
- Execution mode: `execute=true` (one recommended action)
- Result: specialist recommendation executed `go_to_room`; reached kitchen after 74 motions
- Deterministic HumanoidGuard: applied
- Replans: 0
- Fallen: no
- Evidence: `screenshots/03_Robot_Execution/20261124T082259Z_live_coordinate_agents_kitchen_retry_before.png`
  and `screenshots/03_Robot_Execution/20261124T082722Z_live_coordinate_agents_kitchen_retry_after.png`

The earlier capture attempt using `coordinate_agents` was preserved as a
rejected safety/integration record; it exposed that the evidence CLI only
dispatched robot tools. The CLI now dispatches this humanoid session tool
through `MultiAgentCoordinator` without bypassing the guard.

### Reproducible manifest trial

Status: **LIVE VERIFIED**

- Manifest: `manifests/live_webots_kitchen_navigation.json`
- Trial: `results_experiments/live_webots_kitchen_navigation_20261124T083339Z/trial.json`
- Starting pose: `(4.800, 3.101, 180.0 deg)`, room `living_room`
- Final pose: `(4.107, 5.665, 136.0 deg)`, room `kitchen`
- Success: `true`
- Replans: `0`
- Failures: none
- Execution time: `231.606 s`
- Guarded tool calls: `1`

## Latest rerun

Date: 2026-11-24

The rerun covered the two tasks that failed in the earlier 19-task run.

| Task | Result |
|---|---|
| `clean_house` | PASS |
| `guard_stops_wall_walk` | PASS |

Summary:

- Tasks: 2/2
- Success: 100%
- Goal-conditioned success: 100%
- True collisions: 0
- Falls: 0

Artifact:
[20261124_011941](results/20261124_011941)

## 2026-11-25 bathroom cleaning smoke trial

Status: **LIVE ACTION SUCCEEDED; MCP RESPONSE TIMED OUT**

- MCP task: `clean_room(room=bathroom, pattern=quick, mode=vacuum)`
- Coverage: `50.2%` (34% required)
- Replans, bumps and falls: `0`
- Final pose: `(6.711, 6.030, 185.2 deg)`, upright in the bathroom
- Audit log: `results_mcp/nao_session_20261124T172300Z_4976.jsonl`
- No staged screenshots were captured for this direct MCP call.

The Webots controller completed and logged the cleaning task, but the MCP
client timed out while it was still running. Follow-up status calls also timed
out until the action finished. This exposes a control-plane gap: synchronous
long-running tools block the MCP request loop, so clients cannot observe or
cancel the task while it is active. Treat this as one room smoke trial, not
statistical evidence.

## Previous 19-task run

The earlier run passed 17/19 tasks:

- Success: 90%
- Goal-conditioned success: 95%
- SPL: 0.865
- True collisions: 0
- The rerun of both failed tasks passed separately.

Artifact:
[20261123_213853](results/20261123_213853)

## 2026-11-25 async MCP task smoke test

Status: **LIVE VERIFIED — LIFECYCLE AND CANCELLATION**

- `start_task(tool="wave")` returned task `4bd25647bc314a1991ff3b597220c038`.
- Polling reported running progress and then `succeeded` with result `ok`.
- The robot remained upright in the living room at `(4.801, 3.100, 180.0 deg)`.
- The controller remained connected on port 1235 after completion.
- A guarded `go_to_room(kitchen)` task (`8145a0b120f14f9383a5b879ca869639`)
  was cancelled after motion progress; status became `cancelled` at the
  `turn_right_60` safe boundary.
- `resume_task` cleared the stop latch without replaying the cancelled task.
- Final pose was `(4.804, 3.105, 121.0 deg)`, upright in the living room; the
  controller remained connected, ready, and not stopped.
- After verification, the robot was returned to its original heading
  (`179.8 deg`) near its original position (`4.799, 3.096`).
