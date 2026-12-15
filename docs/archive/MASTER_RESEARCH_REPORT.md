# ORBIT: Safety-Gated LLM Control for a NAO Humanoid in Webots

Master research-report source

Status date: 2026-11-24

## Abstract

ORBIT connects a safety-gated humanoid controller to Webots through MCP. A
typed tool registry validates arguments, a deterministic guard checks motion,
and a live pose readback verifies task outcomes. The project combines
closed-loop MetaTool planning, structured map semantics, SQLite memory,
specialist-agent coordination, evidence capture and live benchmarking.

This report reports only verified implementation and measured evidence.
Unit tests are separated from live Webots trials. Historical files are not
reclassified as live evidence solely by their labels or screenshots.

## 1. Research context

Robotic language agents can generate plausible plans that are unsafe or cannot
be executed by the physical system. ORBIT addresses this by keeping geometric
planning and safety independent of the language model. The LLM produces
structured plans, while `HumanoidSession.robot_call` performs deterministic
argument validation, precondition checks and guard checks before motion.

## 2. Research questions

1. Can an LLM translate instructions into executable, typed robot plans?
2. Does execution feedback improve navigation reliability?
3. Does persistent memory retrieve useful prior evidence across processes?
4. Can specialist coordination execute one guarded action?
5. Do no-go zones and stop-latch controls prevent unsafe motion?
6. Can screenshots and task certificates distinguish genuine live evidence?

## 3. System architecture

```text
User / VS Code / Gemini / Groq
             |
        MCP stdio
             |
  HumanoidMcpServer
             |
 Typed registry -> preconditions -> HumanoidGuard
             |
       HumanoidSession
             |
  tcp://127.0.0.1:1235/orbit_nao
             |
      Webots NAO house
             |
  True pose / camera / sonar
```

The MCP server is also the Webots extern Supervisor. It never uses a second
Supervisor process for normal operation.

## 4. Repository structure

- `orbit_mcp_server.py`: process entry point and MCP transport.
- `orbit_ros/mcp_server.py`: MCP tool definitions and dispatch.
- `orbit_ros/humanoid.py`: session, robot backend, guard and navigation.
- `orbit_ros/house.py`: world geometry, rooms, objects and A* planner.
- `orbit_ros/nao_memory.py`: SQLite episodic and semantic memory.
- `orbit_ros/robot_agents.py`: logical specialist-agent coordinator.
- `orbit_ros/metatool/`: planning, validation, execution and repair.
- `orbit_ros/viewpoint.py`: display-only external Webots camera control.
- `orbit_ros/screenshot.py`: genuine Supervisor screenshot capture.

## 5. Safety architecture

Every robot tool passes through typed argument validation and preconditions.
The guard computes a predicted path from the reported pose and blocks motion
that would leave the house or approach walls, furniture, bump obstacles or
no-go zones.

The stop latch prevents later motion until `load_scene` restores the scene.
Safety never depends on memory or LLM output.

## 6. Navigation and pose

Navigation uses a 0.1 m A* grid over house geometry. Each macro expands into
primitive motions. Every primitive reads the live pose back from Webots and
checks turn or displacement accuracy.

## 7. Scene semantics

The scene graph combines:

- live pose and room;
- house geometry;
- live obstacle scan;
- map-known furniture positions;
- visible-map objects in the simulated field of view.

It explicitly marks image classification and moving-object tracking unknown.
Map-derived visibility is not presented as visual recognition.

## 8. Closed-loop planning

MetaTool planning follows plan, validate, execute, observe, verify and repair.
Plan validation happens before motion. Execution calls
`HumanoidSession.robot_call`, which retains deterministic safety controls.

The live Groq trial produced a valid `go_to_room(kitchen)` plan and reached
the kitchen with a passed task certificate.

Manifest trials with `planner.mode: "closed_loop"` now dispatch a natural
language instruction through `plan_and_execute` when no action list is supplied.
The configured provider/model are forwarded through MCP; this runner path is
unit-tested but still needs a fresh live Webots verification.

## 9. Persistent memory

`NaoMemory` stores episodic task records and semantic strategies in SQLite.
Memory is advisory and cannot alter guard decisions. New success episodes
require independent task verification.

A fresh process retrieved a live-verified kitchen episode and a
`go_to_room(kitchen)` strategy with confidence `1.0`.

## 10. Specialist-agent architecture

The coordinator has logical roles for perception, navigation, planning,
memory, safety and evaluation. It does not create unnecessary model instances.
The default coordinator mode is advisory. `execute=true` executes one
recommended action through `HumanoidSession.robot_call`.

The architecture improves responsibility separation, but no large-scale
single-agent versus multi-agent benchmark is claimed.

## 11. Camera and evidence

The system distinguishes:

- external Webots viewpoint control;
- NAO top-camera PNG capture;
- map-derived scene visibility.

Screenshots use `Supervisor.exportImage` and PNG validation. Metadata records
the pose, scenario, tool, timestamp, experiment ID, optional provider/model and
live/provenance status. Live manifest trials attempt an initial, per-action and
final capture, with each record linked to the same experiment ID. The new
staged-capture path is unit-tested but not yet live-verified.

The live camera audit captured overview, closeup, target and follow frames.
The robot did not move during camera changes (`0.000 m`). The target frame was
raised and widened after visual inspection showed that the first framing was too
close to the house plane. Screenshot filenames include sub-second uniqueness,
PNG structure is validated completely, and injected backends cannot be labeled
as live Webots evidence.

## 12. Unit and live testing

Unit tests run the kinematic FakeNao and Python modules. They do not prove live
robot behavior. Live tests require Webots and the `127.0.0.1:1235` controller.

The complete non-live suite passed. Focused memory, screenshot, safety and
humanoid suites passed. Live health probes returned genuine pose data.

## 13. Navigation results

Three kitchen navigation repetitions:

| Trial | Motions | Final pose | Success |
|---|---:|---|---|
| 1 | 60 | `(4.092, 5.650, 154.4 deg)` | PASS |
| 2 | 70 | `(4.094, 5.660, 134.6 deg)` | PASS |
| 3 | 68 | `(4.097, 5.658, 154.0 deg)` | PASS |

- Success: 3/3.
- Mean motions: 66.
- Mean final distance from `(3.900, 5.800)`: 0.235 m.
- Replans: 0.
- Falls: 0.
- Kinematic fallbacks: 0.

## 14. Motion accuracy

Measured forward cycles:

- 0.094 m
- 0.095 m
- 0.095 m

Mean forward displacement: 0.095 m.

Turn measurements:

- right 40 degrees: 39.3 degrees, error 0.7 degrees;
- left 40 degrees: 39.4 degrees, error 0.6 degrees;
- right 60 degrees: 58.8 degrees, error 1.2 degrees.

Mean turn error: 0.833 degrees.

## 15. Closed-loop provider result

The Groq `openai/gpt-oss-120b` trial planned and executed
`go to the kitchen`:

- Initial pose: `(4.799, 3.101, 180.0 deg)`.
- Final pose: `(4.102, 5.654, 156.1 deg)`.
- Tool calls: 1.
- LLM calls: 2.
- Validation rounds: 2.
- Repairs: 0.
- Falls: 0.
- Mean turn error: 0.8 degrees.
- Mean walking displacement: 0.094 m.
- Task certificate: passed.

## 16. Memory and specialist comparisons

Memory-on and memory-off kitchen trials both passed. Memory-off used 70
motions and 244.956 s; memory-on used 74 motions and 261.004 s. This single pair
does not establish a benefit or a cost penalty statistically.

Reproducible manifest reruns were also completed. Direct reached the kitchen in
225.520 s, specialist execution in 226.723 s, and memory-on in 210.384 s.
These are single-pair samples, not statistical performance results.

The execute-enabled coordinator reached kitchen in one live trial after 72
motions. Memory, perception and navigation inputs were advisory and the
deterministic guard remained authoritative.

A matched direct-versus-specialist pair was also measured. Direct navigation
used 65 motions in 225.768 s and reached `(4.133, 5.647, 134.6 deg)`.
Specialist execution used 67 motions in 233.832 s and reached
`(4.132, 5.634, 154.3 deg)`. Both passed with zero replans and falls. The
single pair establishes no statistical performance advantage or disadvantage.

## 17. Safety results

A live no-go-zone at `(4.200, 3.100)` with radius `0.400 m` rejected navigation.
The robot stayed `0.599 m` from the zone center.

A live stop-latch trial rejected `walk_forward` after `stop_robot`, with no
pose change.

A broader repetition set repeated the no-go and stop-latch checks three times.
No-go blocking passed 3/3 with 0 zone entries. Stop-latch blocking passed
3/3 with unchanged x, y and yaw in every trial.

## 18. Cleaning result

A live kitchen vacuum cleaning passed the 34% quick-sweep threshold at 39%.
The brush verification initially exposed a stale geometry mismatch. After
synchronization, the measured and expected brush positions matched at
`0.000 m` error.

The pre-fix failed verification is preserved as an audit record.

## 19. Known limitations

- Small live sample sizes limit statistical inference.
- No real image classifier or person tracker is implemented.
- Physical NAO hardware and telemetry are outside scope.
- LLM comparisons used Groq only for provider-backed trials.
- Memory performance needs repeated controlled trials.
- Multi-agent architecture is advisory and guarded single-step, not a large
  independently trained agent ensemble.
- Historical evidence must be examined individually for provenance.

## 20. Evidence appendix

### Reproduction commands

```powershell
# Health check
.\.venv\Scripts\python.exe orbit_mcp_server.py --health-check --verify-robot

# Unit suite
.\.venv\Scripts\python.exe -m pytest -m "not live" -q

# Live task capture
.\.venv\Scripts\python.exe tools\capture_evidence.py task `
  --scenario audit_turn_right `
  --start-room living_room `
  --instruction "turn right 40 degrees" `
  --tool turn --args '{"direction":"right","degrees":40}'

# Live provider closed loop
.\.venv\Scripts\python.exe -c `
  "from orbit_ros.humanoid import HumanoidSession; from orbit_ros.mcp_server import HumanoidMcpServer; s=HumanoidSession(sim='webots',log_dir=False,memory=False); s.load_scene('living_room'); print(HumanoidMcpServer(s,'report').call_tool('plan_and_execute',{'instruction':'go to the kitchen'}))"
```

### Primary measured evidence

- System audit: `docs/archive/COMPLETE_SYSTEM_AUDIT_20261124.md`
- Benchmark report: `benchmarks/benchmark-results.md`
- Phase/reliability reports: `benchmarks/reports/`
- Navigation repetitions: `results_live/benchmark_kitchen_20261124T180157Z/summary.json`
- Memory verification:
  `results_live/memory_restart_verified_20261124T181431Z/first_process.json`
  and `second_process.json`
- Provider task certificate:
  `results_research/certificate_20261124T174502Z/certificate.json`
- Manifest rerun:
  `results_experiments/live_webots_kitchen_navigation_20261124T190658Z/trial.json`
- Cleaning failure and rerun evidence:
  `results_live/live_clean_kitchen_20261124T183936Z/summary.json`
- Quarantined memory probes:
  `results_quarantine/memory_probes_20261124T180000Z/README.md`

## Conclusion

The core ORBIT system is implemented and several capabilities are live
verified. Navigation, provider planning, memory persistence, coordinator
execution, safety, camera capture and cleaning have reproducible evidence.
The system should not be described as complete for physical robotics,
real visual recognition or statistically robust multi-agent improvement.
