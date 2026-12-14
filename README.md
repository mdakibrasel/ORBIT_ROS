# ORBIT ROS

**Safety-gated humanoid robotics research in Webots, operated through MCP.**

ORBIT ROS connects AI clients to a simulated NAO humanoid in a furnished Webots
house. The project combines typed Model Context Protocol (MCP) tools, deterministic
validation, bounded execution, task monitoring, optional SQLite memory, and
timestamped experiment evidence.

![Live NAO robot on the ORBIT ROS charging dock](screenshots/profile_gallery/00_nao_live_hero.png)

*Live scene capture from 14 December 2026. The image documents the docked robot and
house scene; it is not evidence of a completed task.*

## System views

<table>
  <tr>
    <td align="center">
      <img src="screenshots/profile_gallery/01_architecture.svg" alt="ORBIT ROS architecture" width="420"><br>
      <strong>System architecture</strong>
    </td>
    <td align="center">
      <img src="screenshots/profile_gallery/10_live_full_house.png" alt="Live full-house Webots view" width="420"><br>
      <strong>Full-house Webots view</strong>
    </td>
  </tr>
  <tr>
    <td align="center">
      <img src="screenshots/profile_gallery/07_live_grasp.png" alt="Live NAO box-grasp task" width="420"><br>
      <strong>Live box grasp</strong>
    </td>
    <td align="center">
      <img src="screenshots/profile_gallery/08_live_placed.png" alt="Live NAO box-placement task" width="420"><br>
      <strong>Live box placement</strong>
    </td>
  </tr>
  <tr>
    <td align="center">
      <img src="screenshots/profile_gallery/09_live_cleaning.png" alt="Live NAO cleaning task" width="420"><br>
      <strong>Live cleaning task</strong>
    </td>
    <td align="center">
      <img src="screenshots/profile_gallery/02_live_dashboard.png" alt="ORBIT ROS operations dashboard" width="420"><br>
      <strong>Operations dashboard</strong>
    </td>
  </tr>
</table>

## At a glance

- **Simulation:** Webots R2027a with a bundled NAO house world.
- **Control:** MCP over stdio and a Webots external Supervisor controller.
- **Safety:** Typed argument validation, precondition checks, no-go zones,
  stop-latch handling, and bounded primitive execution.
- **Memory:** Optional SQLite-backed task experience and retrieved guidance.
- **Platform:** Windows and PowerShell.
- **ROS 2:** ROS 2 is not integrated or used at runtime. MCP is not a ROS interface.

## Architecture

![ORBIT ROS architecture](docs/assets/orbit_architecture.svg)

Robot requests follow a guarded path:

1. Validate the typed MCP arguments.
2. Check task preconditions and simulator state.
3. Apply deterministic map, obstacle, no-go-zone, and stop/fall checks.
4. Execute permitted primitives or bounded task plans.
5. Read state back from Webots.
6. Verify the outcome and record evidence.

## Implemented areas

- Guarded navigation and room movement.
- Object and table operations.
- Cleaning routines and coverage evidence.
- Charging dock state and operations dashboard.
- Display-camera modes and task framing.
- Task planning, execution monitoring, cancellation, memory, and evidence capture.
- Three-dimensional house scenes and central image metadata.

## Evidence and verification

- [Screenshots and gallery index](screenshots/README.md)
- [Benchmark results](benchmarks/benchmark-results.md)
- [Fix log](docs/FIX_LOG_20261204.md)
- [Architecture notes](docs/ARCHITECTURE.md)
- [Safety model](docs/SAFETY.md)
- [MCP tool reference](docs/MCP_TOOLS.md)
- [Implemented versus proposed features](docs/IMPLEMENTED_VS_PROPOSED.md)

Evidence folders and result summaries distinguish successful runs, rejected
actions, failed routes, and limitations. Screenshots alone are not evidence of
task success unless supported by a timestamped result or sidecar.

## Quick start

Requirements:

- Windows 10 or later
- Python 3.10 or later
- Webots R2027a
- VS Code, optional, for the included MCP configuration

```powershell
git clone https://github.com/mdakibrasel/ORBIT_ROS.git
cd ORBIT_ROS
.\START_STOP_ORBIT.ps1 -Mode setup
.\START_STOP_ORBIT.ps1 -Mode start
```

The main house world is [orbit_house.wbt](webots/worlds/orbit_house.wbt).

Use the repository setup scripts rather than running directly from a protected
folder or an extracted archive.

## Limitations

- The robot is a simulated NAO in Webots, not a physical robot.
- The house map is predefined; general-purpose SLAM and recognition are not claimed.
- Getting up from a back fall remains unresolved.
- Successful selected trials do not establish universal route or task reliability.
- Cleaning coverage is estimated from brush paths, not measured by dirt sensors.
- The software guard is not a safety certification or a guarantee against every failure.
- ROS 2 integration is planned future work, not runtime functionality.

## Repository map

- `orbit_mcp_server.py`: MCP server entry point.
- `orbit_ros/nao/`: NAO session, tools, house model, guard integration, camera, and memory.
- `tools/`: setup, live experiments, evidence capture, reports, and maintenance utilities.
- `tests/`: automated test suites.
- `screenshots/`: curated image and plot evidence.
- `docs/`: architecture, safety, MCP, implementation status, and reports.

## License

See [LICENSE](LICENSE).
