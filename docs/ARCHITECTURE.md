# ORBIT ROS NAO: System Architecture & Execution Flow (v1.00)

Section headings that name an older version (v0.16.x) record when that part was introduced.

## Components

| Component | File | Role |
|---|---|---|
| MCP client | Claude Desktop / VS Code Agent / Gemini CLI / `orbit_chat.py` | Spawns the MCP server over **stdio** and keeps it alive for the whole session. |
| MCP server | `orbit_mcp_server.py` | Entry point. Parses args, sets up the stdio JSON-RPC transport, builds the session, serves tools. |
| JSON-RPC / tools layer | `orbit_ros/nao/mcp_server.py` (`HumanoidMcpServer`) | MCP `initialize`/`tools/list`/`tools/call`. Maps tool names to session methods; builds tool schemas from the registry. |
| Session (core logic) | `orbit_ros/nao/humanoid.py` (`HumanoidSession`) | The single path to the robot: call budget -> argument validation -> preconditions -> safety guard -> motion. Owns pose, cleaning, memory, planning. |
| Tool registry | `orbit_ros/nao/toolspec.py` + `HUMANOID_TOOLS` | Authoritative list of robot tools with typed `Arg`/`ToolSpec` definitions; re-checks every argument. |
| Safety guard | `HumanoidGuard` (in `humanoid.py`) | Vetoes any motion that would hit a wall/furniture/bumped obstacle or enter a no-go zone, predicted from the **reported** pose. Cannot be switched off. |
| Robot backend | `WebotsNao` / `FakeNao` (in `humanoid.py`) | `WebotsNao` is a Webots R2027a extern **Supervisor** controller; `FakeNao` is a kinematic stand-in for unit tests. |
| House model | `orbit_ros/nao/house.py` | Single source of truth for rooms, furniture, the robot's map and the A* planner. `tools/make_house_world.py` writes the `.wbt` from it. |
| Webots world | `webots/worlds/orbit_house.wbt` | The furnished one-floor house (kitchen, bathroom, bedroom, living room). The NAO is an `<extern>` controller named `orbit_nao`. |
| Memory | `orbit_ros/nao/nao_memory.py` | Advisory SQLite store (`recall_memory`); live sensors + guard always win. v2 (Phase 10) adds episodic task memory + semantic strategies + `task_memory` retrieval — still evidence-only. See `docs/MEMORY_MODULE.md`. |

## Transport (default port 21235; any port through `WEBOTS_CONTROLLER_URL`)

```
+-------------+   stdio (JSON-RPC 2.0)   +----------------------+  tcp://127.0.0.1:21235   +------------------+
| MCP client  | <----------------------> |  orbit_mcp_server.py | <----------------------> |  Webots R2027a   |
| (LLM agent) |   newline-delimited      |  = HumanoidSession   |   extern controller      |  orbit_house.wbt |
|             |                          |    = WebotsNao       |   'orbit_nao'            |  (NAO + house)   |
+-------------+                          +----------------------+                          +------------------+
```

- The MCP server **is** the single Webots extern controller. It connects in-process to the port Webots was started on (`orbit_ros/ports.py`: `WEBOTS_CONTROLLER_URL`, else `.orbit_runtime.json`, else the default 21235).
- Why 21235: until 6 December 2026 the default was 1235. That port lies inside the dynamic (ephemeral) port range of the
  development machine (1024-15000; the Windows default range is 49152-65535), and the system gives ports of that range to
  any program that opens a listener without naming a port. Webots asked for a port another program listens on silently
  listens on the next one (measured live, `results_experiments/port_collision_*`), and the launcher then waited on the
  wrong port.
  21235 is outside the dynamic ranges of Windows, Linux (32768-60999) and macOS. The launchers (`orbit_webots.py`,
  `START_STOP_ORBIT.ps1`) check the port Webots really listens on and start again on a free port if it moved
  (fix log #69-#71, `tools/live/port_isolation_live.py`).
- The MCP client keeps that one server process alive for the whole session, so the controller stays connected (Webots drops an extern
  controller only when its process ends). `--keep-alive` keeps Webots connected after a one-shot self-test ends.
- There is no relay process: the MCP server connects to Webots directly.
- Only **one** extern controller can own the NAO at a time (Webots limitation). Run either the live MCP server or the standalone
  `tools/nao_benchmark.py`: not both simultaneously.

## The one path from a tool call to the robot

```
tools/call (name, args)
  -> HumanoidMcpServer.call_tool
     - session tool (read-only: get_status, connection_status, house_info, ...) -> HumanoidSession method, returned directly
     - robot tool -> HumanoidSession.robot_call:
         1. call budget (max_calls per scene; runaway protection)
         2. validate_humanoid_call  (tool exists, typed args in range)        -> "rejected" (NOT sent)
         3. preconditions           (not stopped; upright unless safety tool) -> "rejected"
         4. HumanoidGuard.check     (bounds, furniture, bumps, no-go zones)   -> "vetoed"   (NOT sent)
         5. backend motion          (WebotsNao plays the .motion / Supervisor move)
         6. pose read back from the simulator; belief + memory update
  -> JSON {status: ok|rejected|vetoed|failed|error, ...} back to the agent (isError set for anything but ok)
```

- Macros (`go_to`, `go_to_room`, `go_to_object`, `tour_house`, `run_plan`, `clean_*`) expand into primitive motions and **each primitive is
  checked again** by the guard, so a macro is never a way around safety.
- `stop_robot` latches: every later motion is rejected until `load_scene`.
- Walking is open-loop: distances per Webots walking cycle vary, so the session reads the true pose back after every motion instead of
  assuming how far the robot went.

## Startup

1. `.\START_STOP_ORBIT.ps1 -Mode server` opens `orbit_house.wbt` in realtime mode on controller port 21235 (or the next free one, recorded in `.orbit_runtime.json`); the NAO waits
   for its extern controller.
2. The MCP client launches `orbit_mcp_server.py --robot nao --sim webots` (over stdio); the server finds the port through `orbit_ros/ports.py`, connects directly and the NAO
   starts responding. `--keep-alive` keeps Webots connected after a self-test.

## Failure handling

- A transient `WebotsNao.step() == -1` (world paused/reloaded) raises `RuntimeError("Webots simulation ended")`; `robot_call` surfaces it as
  a `{status: error}` result rather than crashing the server, so the agent can retry. (Reliability-hardened in v0.16.5: the pose read used
  for validation and the `_trace` audit path are both resilient to a dead backend, so a lost connection never raises out of `robot_call`;
  the stop-latch and argument validation still fire. See `benchmarks/reports/RELIABILITY_REPORT.md`.)
- `connection_status` reports whether the controller is actually connected (real `sup.getSelf()`), not merely whether a port is open.
- `look`/camera and perception are computed from the house map (not image recognition), so a missing Webots furniture PROTO only removes
  that item from the picture; the map and guard are unaffected.

## Controller lifecycle (confirmed Phase 8)
- The extern controller **exits at the end of each MCP session**; it is not resident. Webots keeps the robot/world and, on controller exit,
  keeps its controller port listening and re-accepts the next controller.
- **Reconnection = a new process.** Webots allows only one `Robot`/`Supervisor` per controller process
  (`Error: only one Robot instance can be created per controller process.`), so a session never re-instantiates `WebotsNao` in-process.
  After a detected fault, the MCP server replies without replaying the interrupted action and exits; the launcher records recovery state.
  A fresh process attaches without resetting pose and locks motion until `load_scene`. The host must restart the MCP process.
  The historical Phase 8 fresh-process reconnect latency was ~0.5–0.6 s (3/3 trials).

## Memory layer (Phase 10, v0.16.6)

`orbit_ros/nao/nao_memory.py` (`NaoMemory`, SQLite) is a **leaf module** (imports nothing from the robot/planner layers; the session passes it
the house vocabulary). Full design: `docs/MEMORY_MODULE.md`.

- **Working memory**: session fields (`last_task`, `_dbg`, `replans`, live `_pose()`), current process only.
- **Episodic memory** (`episodes` table): one row per task, instruction, normalized goal, start/final pose, planned vs executed, outcome,
  success, replans, feedback, provenance.
- **Semantic memory** (`strategies` table): distilled `(goal, tool, args)` with success/failure counts, confidence, `verified` flag.
- Schema is versioned (`meta.schema_version=2`); v1 dbs migrate in place; WAL + busy-timeout make writes recoverable.

Pipeline with memory (extends "the one path"):
```
instruction -> live pose -> task_memory(instruction) retrieval -> brief prepended to the REAL LLM request
            -> LLM picks MCP tools -> argument validation -> HumanoidGuard -> real motion -> observe true pose
            -> record_episode(...) + learn_strategy(...) write-back -> next task can retrieve it
```
Invariants (tested + live-verified in Phase 10): current observations and the guard always override memory; memory cannot bypass safety,
the stop-latch, or argument validation; retrieval failure returns empty (never fabricated); a broken db leaves the robot operational.
Config: `--no-memory`, `--no-memory-retrieval`, `--no-memory-write`, `--memory-db`, `--memory-max-records`; the active config is printed at
startup (`[orbit-mcp] memory: ...`). Two read-only MCP tools expose memory to the LLM: `recall_memory` and `task_memory` (45 tools total).

## Adaptive viewpoint (Phase 12, v0.16.5)

`orbit_ros/nao/viewpoint.py` adapts the Webots camera for visualization: **display only**, wired into the live harness, never affecting
physics, navigation, planning or outcomes. Modes: overview (top-down, default start/reset), follow (built-in Viewpoint `follow`/
`followType`/`followSmoothness`), target (frames NAO + target via a copied `look_at_rotation`), demo (follow + HUD). It uses the one
existing `WebotsNao` Supervisor (no second controller); a viewpoint change is rendered by advancing the existing controller a few frames
(`Viewpoint.render`), which does not command robot motion. Full design + live evidence: `docs/VIEWPOINT_SYSTEM.md`,
`docs/archive/PHASE12_INTEGRATION_REPORT.md`.



## Phase 17: MetaTool research upgrades (config-switched, safety-preserving)

New modules under `orbit_ros/metatool/` extend the plan→validate→execute→verify→repair loop. Every one has a
configuration switch, defaults to the prior behaviour, and does **not** bypass `HumanoidSession.robot_call` or the
`HumanoidGuard`. Full status, evidence paths and limitations: `docs/archive/PHASE17_RESEARCH_UPGRADES_REPORT.md`.

| Module | Role | Switch | Status |
|---|---|---|---|
| `validator.py` (`REFUSAL_MISMATCH`) | refuse any plan that both refuses and requests motion (zero-motion invariant) | `validate(check_refusal=True)` | CODE-CHECK |
| `validator.py` (`INCOMPLETE`) | flag goal targets not addressed; drive bounded refinement | `Config.check_complete` | CODE-CHECK |
| `tool_retrieval.py` | show planner a tool subset; validator keeps full catalogue; bounded full-catalogue retry | `Config.use_tool_retrieval`, `retrieval_k` | CODE-CHECK |
| `safety_gate.py` | deterministic AUTHORIZE/DEFER/REJECT + Task Safety Contract (LLM cannot override abort) | `Config.use_safety_gate` | CODE-CHECK |
| `tool_manifest.py` | fail-closed SHA-256 tool-manifest integrity (`configs/tool_manifest.lock`) | env `ORBIT_TOOL_MANIFEST_CHECK=1` | CODE-CHECK |
| `prompts._as_data` + `SYSTEM_RULES` | fence untrusted names/memory as DATA (injection hardening) | always on | CODE-CHECK |
| `root_cause.py` | fixed failure taxonomy; attribute earliest contributing step | wired into `_repair` | CODE-CHECK |
| `voting.py` | consistency vote over normalized goals | `Config.vote_k>1` | CODE-CHECK |
| `judge.py` | advisory plan review (never overrides hard checks) | off by default | CODE-CHECK |
| `memory_view.py` | consolidated scene subgraph + short-term view (read-only) | read-only helper | CODE-CHECK |
| `monitors.py` | in-step runtime monitor **evaluator** (not wired into the live motion loop) | evaluator only | CODE-CHECK; live wiring BLOCKED |
| `clarify.py` | calibrated clarification (falls back to deterministic triggers with no dataset) | — | CODE-CHECK; calibration data BLOCKED |

Live acceptance for all of the above is BLOCKED this session (Webots not running); see the report's limitations.

## December 2026 additions

- **Webots R2027a.** All live results since December 2026 come from R2027a (`C:\Program Files\Webots`, ucrt64 build), port 1235 until 6 December 2026 and 21235 from then on.
- **Conversation modes** (`orbit_ros/nao/conversation.py`, used by `orbit_chat.py`, `scripts/voice_chat.py`, `START_STOP_ORBIT.ps1`):
  `stepwise` (ReAct-style: the model calls tools one by one), `plan` (one `plan_and_execute` call), and `auto` (default):
  a routing step sends small talk to a plain reply, questions to the read-only sensing tools only, and physical
  instructions to `plan_and_execute`.
- **Planner execution memory** (`orbit_ros/metatool/scratchpad.py`, `executor.py`): the plan, every step's observation and
  every replan are written to `results_mcp/scratchpad_latest.json` after each step. After each completed step the remaining
  steps are re-validated against live facts and replanned when an observation invalidates them; a repair that changes the
  goal is rejected (drift guard); identical read-only calls in an unchanged state reuse the earlier observation.
- **Cost instrumentation**: `orbit_chat.ChatModel.usage` (provider token counts, latency, rate-limit waits), planner token
  metrics in `plan_and_execute`, dated prices in `configs/pricing.json`, and `tools/cost_experiment.py`.
- **Experiment screenshots** (`orbit_ros/nao/experiment_shots.py`): with `ORBIT_EXPERIMENT_SHOTS=<experiment id>`, every
  macro or effector tool call is photographed before, during (stage events: at source table, grasp lifted/failed, at
  destination table, entering a room) and after, with unedited Supervisor exports and JSON sidecars in
  `results_experiments/<experiment id>/screenshots/`. Capture never changes or stops a task.
- **Fix log**: `docs/FIX_LOG_20261204.md` lists every December bug with root cause, change, evidence and status.
