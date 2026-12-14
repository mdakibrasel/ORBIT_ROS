# ORBIT Complete System Audit - 2026-11-24

## Audit scope

This audit separates implementation evidence from live Webots evidence. Unit
tests prove code behavior only. Historical report files are treated as historical
evidence, not automatically as live verification.

## Live verification summary

Webots R2025a was running on `127.0.0.1:1235` and returned genuine supervisor
pose data during this audit.

| Feature | Status | Result |
|---|---|---|
| Controller connection | LIVE VERIFIED | Health probe returned pose `(4.800, 3.100, 180.0 deg)` |
| Forward motion | LIVE VERIFIED | One cycle moved from `(4.800, 3.100)` to `(4.705, 3.089)`, no fall |
| Turning | LIVE VERIFIED | 40-degree right turn measured `140.6 deg` from `180.0 deg` |
| Onboard camera | LIVE VERIFIED | `look` returned a real PNG from `CameraTop` |
| External viewpoint | LIVE VERIFIED | Built-in Webots follow view activated for `orbit_nao` |
| Pose readback | LIVE VERIFIED | Live x, y, yaw and fallen state were recorded |
| Scene graph | LIVE VERIFIED | Live pose, map geometry and obstacle scan were returned |
| Navigation guard | LIVE VERIFIED | Unsafe `go_to (0.2, 3.1)` was rejected with no pose movement |
| No-go zone | LIVE VERIFIED | A `(4.2, 3.1, 0.4 m)` live zone blocked an attempted route |
| Stop latch | LIVE VERIFIED | Motion was rejected after stop and pose remained unchanged |
| Kitchen cleaning | LIVE VERIFIED AFTER FIX | Coverage passed at 39%; synchronized brush position now verifies at 0.000 m error |
| Specialist coordination | LIVE VERIFIED | `execute=true` reached the kitchen after 72 motions with no replans |
| Persistent memory | LIVE VERIFIED | Verified kitchen episode and strategy persisted across fresh processes |
| Provider closed loop | LIVE VERIFIED | Groq produced a validated plan and executed `go_to_room` in real Webots |
| Automatic screenshots | LIVE VERIFIED | Genuine Supervisor PNG and JSON sidecars were created |
| Camera angle audit | LIVE VERIFIED | Overview, closeup, target and follow PNGs captured; robot movement 0.000 m |
| Unit suite | PASS | `pytest -m "not live"` completed successfully |

## Feature classification

| Area | Classification | Evidence |
|---|---|---|
| Typed tool arguments | WORKING | Humanoid tool registry and call validation |
| HumanoidGuard | WORKING | Live unsafe navigation rejection |
| Stop latch | IMPLEMENTED; LIVE NOT RE-EXECUTED | Unit and historical live evidence |
| Room/object navigation | IMPLEMENTED; PARTIALLY LIVE VERIFIED | Historical kitchen navigation evidence exists |
| Camera following | LIVE VERIFIED | Built-in Webots `Tracking Shot` and genuine screenshot |
| Onboard top-camera access | LIVE VERIFIED | Live PNG returned by `look` |
| Scene semantics | IMPLEMENTED; LIVE VERIFIED | Deterministic scene graph plus live pose and map geometry |
| Closed-loop MetaTool | LIVE VERIFIED | Groq `plan_and_execute` reached the kitchen and produced a passed task certificate |
| Persistent SQLite memory | LIVE VERIFIED | A verified live episode and strategy were retrieved from a fresh process |
| Specialist coordination | LIVE VERIFIED | `execute=true` ran one recommendation through the deterministic guard |
| Real image recognition | MISSING | Scene graph explicitly reports it unavailable |
| Physical battery/temperature | MISSING | Not present in the Webots simulation |
| Physical hardware interaction | MISSING | Webots-only implementation |

## Corrected gap

The evidence task runner originally routed every named tool through
`HumanoidSession.robot_call`. This incorrectly rejected session tools such as
`camera`. The runner now dispatches `camera` to `HumanoidSession.camera` and
keeps specialist coordination through `MultiAgentCoordinator`.

A focused live rerun verified camera follow mode:

- `available=true`
- `builtin_follow=true`
- `follow=orbit_nao`
- `followType=Tracking Shot`
- Before/after PNG files and metadata were created

## Historical evidence audit

The repository contains many historical PNG, JSON, CSV and Markdown files.
They are retained rather than silently deleted. Files without a valid
`orbit.screenshot_metadata/v1` sidecar or genuine Webots provenance are not
reclassified as `LIVE VERIFIED`.

The normalized report index found a majority of reports marked unverified or
without a live provenance record. The audit does not use such files as proof of
new runtime behavior.

## Remaining work

1. Expand the memory and multi-agent comparisons beyond single-pair samples.
2. Run additional rooms, objects and cleaning patterns beyond kitchen trials.
3. Run at least 50 user-labelled instructions if calibrated clarification is added.
4. Wire image/person sensing only after a real sensor implementation is available.
5. Live-verify staged experiment screenshots and provider/experiment-ID linkage.

## 2026-11-25 implementation follow-up

Closed-loop experiment manifests now dispatch `plan_and_execute` through the
humanoid MCP tool handler when they include an instruction but omit an explicit
action list. Provider/model overrides are carried from the manifest into the
MCP planner call. Live experiment trials now record a unique experiment ID and
attempt initial, per-action and final Webots captures; capture failures are
preserved as evidence errors rather than hidden as task failures.

Standalone evidence captures also generate or accept an experiment ID and
record provider/model fields in both the JSON record and screenshot sidecar.
These changes pass targeted non-live tests; staged capture behavior has not yet
been re-run against a reloaded live Webots world.

The 2026-11-25 live bathroom quick-vacuum smoke trial completed at 50.2%
coverage against a 34% threshold, with zero replans, bumps or falls. Its server
audit record confirms success, but the MCP client timed out during execution
and follow-up status requests were blocked until completion. This is one live
trial, not statistical evidence, and exposes the outstanding synchronous-task
control-plane gap in the currently running process.

Source now offers `start_task` and `get_task_status` for asynchronous robot
actions. The task worker publishes motion/pose progress, allows status polling
and cooperative cancellation between motion primitives, and blocks competing
robot calls while active. Existing direct robot tools remain synchronous for
compatibility. Targeted non-live tests passed, and the basic async
start/progress/completion lifecycle was subsequently live-verified on
2026-11-25 with a Webots `wave` task. A guarded `go_to_room` task was also
cancelled at a safe motion boundary; `resume_task` cleared the stop latch
without replaying the task, and health remained ready and upright.

## Integrity corrections

The evidence runner now marks advisory `coordinate_agents` calls as
`NOT TESTED` instead of `ok`, because reading specialist context does not prove
robot execution.

Task-memory success recording now requires the session's independent task
verification to pass. It does not accept a tool status alone as proof of goal
completion.

Two memory probe databases created during restart testing are preserved under
`results_quarantine/memory_probes_20261124T180000Z/`. They are not live task
evidence because they did not establish goal completion through navigation.

## Release status matrix

| Capability | Implementation | Live verification |
|---|---|---|
| MCP/Webots transport | IMPLEMENTED | LIVE VERIFIED |
| Typed validation and safety guard | IMPLEMENTED | LIVE VERIFIED |
| Stop latch and no-go zone | IMPLEMENTED | LIVE VERIFIED |
| Pose and navigation readback | IMPLEMENTED | LIVE VERIFIED |
| External viewpoint and onboard camera | IMPLEMENTED | LIVE VERIFIED |
| Structured scene graph | IMPLEMENTED | LIVE VERIFIED |
| Closed-loop Groq MetaTool | IMPLEMENTED | LIVE VERIFIED for kitchen navigation |
| Closed-loop manifest execution | IMPLEMENTED | UNIT VERIFIED; LIVE PENDING |
| Async task lifecycle and cancellation | IMPLEMENTED | LIVE VERIFIED with `wave` and guarded navigation cancellation/recovery |
| Persistent episodic/semantic memory | IMPLEMENTED | LIVE VERIFIED across fresh processes |
| Specialist coordination | IMPLEMENTED | LIVE VERIFIED for one guarded execution |
| Automatic screenshot/metadata capture | IMPLEMENTED | LIVE VERIFIED |
| Experiment IDs and staged screenshot correlation | IMPLEMENTED | UNIT VERIFIED; LIVE PENDING |
| Kitchen cleaning and brush verification | IMPLEMENTED | LIVE VERIFIED after brush synchronization fix |
| Memory benefit benchmark | IMPLEMENTED | NOT STATISTICALLY VERIFIED |
| Multi-agent versus single-agent benchmark | IMPLEMENTED PARTIALLY | NOT LIVE COMPARED at scale |
| Real image recognition | NOT IMPLEMENTED | NOT TESTED |
| Physical robot/hardware integration | NOT IMPLEMENTED | NOT TESTED |
| Human-person tracking | NOT IMPLEMENTED | NOT TESTED |

Verified persistent-memory evidence from 2026-11-24:

- Live first-process navigation reached `(4.097, 5.658, 154.0 deg)` in kitchen.
- Independent task verification passed at `0.24 m` from goal.
- A fresh process retrieved one successful episode and one verified strategy.
- Strategy: `go_to_room(room=kitchen)`, confidence `1.0`.
- Evidence:
  `results_live/memory_restart_verified_20261124T181431Z/first_process.json`
  and `second_process.json`.
