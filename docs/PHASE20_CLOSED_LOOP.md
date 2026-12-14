# Phase 20 — Closed-Loop Task Evidence

## Implemented

### Task certificates

MetaTool execution results now include an `orbit.task_certificate/v1` record:

- success
- final status
- revision
- final pose
- per-step status
- metrics
- root-cause records
- deterministic guard applied flag

### Execution feedback

MetaTool trace events now record:

- pose before each tool call
- pose after each tool call
- repeated calls
- guard blocks
- verification results
- repair attempts
- root-cause attribution

### Specialist coordination

The `coordinate_agents` MCP tool provides advisory output by default:

- perception
- navigation recommendation
- planning context
- memory recall
- safety authorization
- evaluation summary

An explicit `execute=true` runs only the one recommended action through
`HumanoidSession.robot_call`. It does not create an unguarded multi-step agent;
the existing deterministic `HumanoidGuard` remains authoritative. Multi-step
execution remains the responsibility of `MetaToolAgent`.

## Verification

- Focused MetaTool and MCP tests pass.
- Full non-live suite passes.
- Tool manifest remains aligned.
- Coordinator tests prove both no pose change in advisory mode and guarded
  single-step execution when explicitly requested.

## Live status

The live Webots behavior of the new coordinator and certificate fields is not
yet claimed. The next live verification must exercise:

- successful navigation
- blocked navigation
- explicit replanning
- stop-latch recovery
- final pose certificates

### Async task API — 2026-11-25

Status: **LIVE VERIFIED — LIFECYCLE AND CANCELLATION**

- `start_task(tool="wave")` returned an accepted task ID.
- `get_task_status` reported running progress, then `succeeded`.
- The final result was `ok`; the robot remained upright and connected.
- A `go_to_room(kitchen)` task was cancelled at a safe motion boundary and
  reported `cancelled`.
- `resume_task` cleared the stop latch without replaying the cancelled task.
- Final health was ready, connected, upright, and not stopped.

## Not implemented

- Autonomous model training or weight updates
- Physical battery or temperature telemetry
- Real image recognition
- Real human-following control
- A Safety Agent that bypasses or replaces the deterministic guard
