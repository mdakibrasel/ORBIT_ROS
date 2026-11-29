# Phase 21 — Scene Semantics and Reproducible Experiments

## Scene graph

`get_scene_graph` returns a deterministic representation based only on:

- live pose
- house room membership
- house item positions
- map-based field-of-view visibility
- obstacle and sonar scans
- optional task memory

The result separates:

- `observed`: live pose and sensor/map observations
- `inferred`: geometry-derived room and distance relations
- `unknown`: capabilities not implemented, such as image classification,
  moving-object tracking and real camera semantics

The graph never claims visual recognition. Object positions come from the
existing `house.py` map; visibility comes from existing map occlusion logic.

## Experiment manifests

`create_experiment_manifest` and `tools/run_experiment.py` create and run
versioned JSON experiment records.
For Webots trials, the runner takes the same per-checkout controller lock as
the MCP server and refuses to attach while another controller owns it.

A manifest includes:

- scenario
- simulator and start state
- planner/provider configuration
- memory retrieval and write settings
- repair limits
- tool-call limits
- timeout
- random seed
- evaluation metrics

Trial records include:

- manifest fingerprint
- start and final state
- scene graph
- execution status
- failures
- replans
- local output path

## MCP integration

Scene context is available to MetaTool planning and repair prompts through
`get_scene_graph` and `_scene_brief()`.

Memory remains evidence-only: live state and the deterministic safety guard
take precedence.

## Demonstration

Fake-session scene demonstration:

```text
orbit.scene_graph/v1
room=living_room
nodes=40
edges=52
object_classifier=not implemented
```

Reproducible manifest demonstration:

```text
results_experiments/phase21_closed_loop_20261124T023252Z.json
```

Live Webots execution of this specific manifest is not yet claimed. The live
manifest runner demonstration must be repeated on Webots under a controlled
controller configuration before it is published as a live benchmark result.

### Live navigation check

On 2026-11-25, the guarded `go_to_room(kitchen)` action completed through the
connected Webots MCP controller. The MCP request timed out, but independent
verification passed: the robot was upright and 0.29 m from the kitchen goal
(0.45 m tolerance). Evidence:

- `results_live/phase21-live-kitchen-navigation_20261125T022816Z/evidence.json`
- `screenshots/03_Robot_Execution/20261125T022816820300Z_phase21-live-kitchen-navigation_snapshot.png`

This verifies the live navigation action, not the manifest runner. The
manifest's live execution remains unclaimed; the runner correctly refuses to
open a second Webots session while the MCP controller holds the checkout lock.

The long return route to the living room was then run asynchronously with
`start_task`; it succeeded in 170.4 seconds and passed `verify_task` at 0.27 m
from the goal. Evidence:
`results_live/async-navigation-live-verification_20261125T023310Z/evidence.json`.
