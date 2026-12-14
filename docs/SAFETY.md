# Safety Model

## Motion path

Every robot tool follows the same execution path:

```text
MCP tool call
  -> typed argument validation
  -> stop/fall preconditions
  -> HumanoidGuard
  -> primitive motion or plan expansion
  -> pose read-back
  -> verification and audit log
```

## Guard coverage

The guard checks:

- House boundaries
- Furniture and known obstacles
- Added bump obstacles
- User-defined no-go zones
- Stop-latch state
- Upright/fallen state
- Per-motion path bounds

A macro expands into primitive motions. Each primitive is checked independently.

## Stop latch

`stop_robot` prevents all subsequent motion until `load_scene` resets the scene.
Read-only tools remain available after stop.

## Connection loss

The interrupted action is not retried automatically after a detected Webots
connection loss. The MCP process may require a fresh process and the next
connection attaches with motion locked until `load_scene`.

## Simulation limitations

- Cleaning coverage is estimated from brush paths, not dirt sensors.
- Perception is map and field-of-view based, not a trained image-recognition system.
- Battery and physical joint telemetry are not implemented for Webots.
- Camera and viewpoint behavior is display-oriented and does not imply physical vision recognition.
