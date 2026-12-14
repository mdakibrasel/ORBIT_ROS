# ORBIT ROS: Autonomous NAO Humanoid Robotics in Webots

[![Version](https://img.shields.io/badge/version-1.0.0-blue)](https://github.com/mdakibrasel/ORBIT_ROS/releases/tag/v1.0.0)
[![Webots](https://img.shields.io/badge/Webots-R2027a-green)](https://cyberbotics.com/)
[![Python](https://img.shields.io/badge/Python-3.11%2B-blue)](https://python.org/)
[![Platform](https://img.shields.io/badge/Platform-Windows-lightgrey)](https://microsoft.com/windows)
[![License](https://img.shields.io/badge/License-MIT-yellow)](LICENSE)
[![Status](https://img.shields.io/badge/Status-Research%20Prototype-orange)]()
[![MCP](https://img.shields.io/badge/MCP-Enabled-purple)](https://modelcontextprotocol.io/)
[![NAO](https://img.shields.io/badge/Robot-NAO%20V6-red)](https://www.aldebaran.com/en/nao)

> **ORBIT ROS** — **O**pen **R**obotics **B**enchmark for **I**ntelligent **T**asks — is a safety-gated humanoid robotics framework enabling **autonomous navigation, manipulation, and multi-task execution** for the **NAO V6 humanoid** in **Webots R2027a**, operated via **Model Context Protocol (MCP)** with LLM-powered planning.

**Keywords:** humanoid robotics, NAO robot, Webots simulation, autonomous navigation, robot manipulation, MCP tools, LLM planning, safety-gated robotics, sim-to-real, Model Context Protocol

ORBIT connects AI clients (LLMs, VS Code Agent, custom agents) to a simulated NAO humanoid in a furnished house environment. Its MCP server exposes **103 typed robot tools** for navigation, manipulation, perception, and system control, while deterministic validation and safety checks mediate every robot action. The framework includes persistent task memory, experiment manifests, and automated evidence capture.

**Runtime stack:** **Webots R2027a** (physics simulation) • **Webots NAO V6** (humanoid model) • **Python 3.11+** (controller) • **MCP** (AI-to-tool communication) • **LLM** (planning & reasoning). **Despite the name, ROS 2 is not integrated at runtime** — no ROS 2 packages, nodes, topics, or services. MCP is not a ROS interface. ROS 2 integration via `webots_ros2_driver` is planned future work.

![Webots house environment with the NAO robot](screenshots/01_Webots_Environment/20261124T074638Z_live_retry_webots.png)

*The screenshot shows the Webots environment; it is not evidence that a task completed.*

---

### 🚀 Quick Start (Windows PowerShell)

```powershell
# 1. Start Webots + MCP server (one-time setup)
.\START_STOP_ORBIT.ps1 -Mode livecommands

# 2. In another terminal: run live command sweep
.\START_STOP_ORBIT.ps1 -Mode livecommands

# 3. Or launch VS Code Agent with MCP (see docs/MCP_SERVER.md)
```

> **Prerequisites:** Webots R2027a installed at `C:\Program Files\Webots`, Python 3.11+, Git. See [Webots Source Install](docs/WEBOTS_SOURCE_INSTALL.md) for build-from-source.

### Evidence gallery

<table>
  <tr>
    <td align="center">
      <img src="screenshots/01_Webots_Environment/20261124T222300948500Z_camera_full_audit_overview.png" alt="Webots camera overview" width="420"><br>
      <strong>Webots camera overview</strong>
    </td>
    <td align="center">
      <img src="screenshots/01_Webots_Environment/20261124T222300067400Z_camera_full_audit_closeup.png" alt="NAO closeup camera view" width="420"><br>
      <strong>NAO closeup camera view</strong>
    </td>
  </tr>
  <tr>
    <td align="center">
      <img src="screenshots/03_Robot_Execution/20261124T081619Z_live_navigation_kitchen_before.png" alt="Navigation before kitchen task" width="420"><br>
      <strong>Navigation before kitchen task</strong>
    </td>
    <td align="center">
      <img src="screenshots/03_Robot_Execution/20261124T082058Z_live_navigation_kitchen_after.png" alt="Navigation after kitchen task" width="420"><br>
      <strong>Navigation after kitchen task</strong>
    </td>
  </tr>
  <tr>
    <td align="center">
      <img src="screenshots/01_Webots_Environment/20261124T222713301900Z_camera_target_wide_fix_target_wide.png" alt="Target camera framing in the Webots house" width="420"><br>
      <strong>Target camera framing</strong>
    </td>
    <td align="center">
      <img src="screenshots/03_Robot_Execution/20261124T174502Z_live_provider_closed_loop_kitchen_snapshot.png" alt="Provider-backed closed-loop kitchen navigation" width="420"><br>
      <strong>Closed-loop kitchen navigation</strong>
    </td>
  </tr>
</table>

## At a glance

- **Simulation:** Webots R2027a with the bundled NAO house world.
- **Control:** MCP over stdio, connected to the Webots external controller on
  `127.0.0.1:21235` by default; another port is chosen with `WEBOTS_CONTROLLER_URL`
  (or the next free one by `orbit_webots.py start`). The old default 1235 lay in the
  machine's dynamic port range and was moved on 6 December 2026 (see the fix log).
- **MCP tools:** 103, all called in the live tool sweeps of 5 December and 6-7 December 2026.
- **Clients:** VS Code Agent, local text chat, and optional voice input.
- **Providers:** Gemini, Groq, Cerebras, OpenRouter, and OpenAI, subject to
  provider/model configuration. Webots control does not require an API key.
- **Platform:** Windows and PowerShell.

Tool counts can change as the registry evolves. Inspect the active MCP server's
tool list for its current inventory.

## What is new in v1.0.0 (December 2026)

Everything below was run in Webots R2027a on 4-8 December 2026; the result folders are
listed in [docs/FIX_LOG_20261204.md](docs/FIX_LOG_20261204.md). Curated copies are indexed in
[evidence/EVIDENCE_INDEX.md](evidence/EVIDENCE_INDEX.md); all project images (screenshots, camera frames, plots) are
kept in the central [screenshots/](screenshots/) folder, described in [screenshots/README.md](screenshots/README.md).

| Area | Verified result |
| --- | --- |
| Live sweep of all MCP tools | Latest sweep (6-7 Dec, two parts: `results_live/allcmds_20261206T035752Z` and `allcmds_resume_20261207T192526Z`): 103 of 103 commands called, 101 with a successful valid call; 104 of 107 valid calls succeeded; all 25 invalid-argument calls handled correctly; 6 of 7 state checks passed. Failures: `return_chocolate_box` missed the grasp after a successful transfer (box left upright on table 3), `recover_missing_boxes` then did not recover it, and `stand_up` from the back (known limitation). The earlier single-run sweep of 5 Dec (`allcmds_20261205T162126Z`): 102 of 103 with a successful valid call. |
| Navigation & obstacle avoidance | Live navigation from living room to kitchen (`20261124T082058Z`), sofa to bedroom (`20261202T053716Z`), closed-loop provider-backed runs. Dynamic obstacle avoidance with replanning demonstrated (`unmapped_obstacle_overhead_after.png`). |
| Manipulation & transfer | Box pick-and-place transfers between tables (red, blue, orange, green boxes) with visual servoing and pinch-grip grasp. Multi-step sequences: approach → grasp → lift → carry → place. |
| Failure recovery | Autonomous recovery from missed grasps, navigation vetoes, and stalled motions. `recover_missing_boxes` and `settle_retry` behaviors verified. |
| Memory & multi-task | Persistent task memory across sessions. Viewpoint memory for visual relocalization. Multi-target planner (`plan_tasks`, `run_plan`) executes sequences of navigation + manipulation. |
| Visual debugging | Station monitor with real-time status display. Camera tracking modes (track, free, follow). RViz-compatible camera frames. |

## Project layout

```text
START_STOP_ORBIT.ps1       Unified Windows launcher
orbit_mcp_server.py        MCP server entry point
orbit_chat.py              Local text-chat client
voice_chat.py              Local voice client
orbit_dashboard.py         Live monitoring dashboard (local web page, read-only)
orbit_ros/
  nao/                     Live NAO session, MCP, house, memory and evidence
  metatool/                Planning, validation and execution
  ports.py monitor.py      Port selection and terminal/file monitoring
  quota.py pricing.py      LLM token/quota tracking and pricing
  live_status.py           Live feed for the dashboard (logs/live)
  auto_evidence.py         Automatic figures from recorded runs (graphs/)
  dashboard_data.py        Dashboard aggregator; dashboard/index.html the page
tests/
  nao/ metatool/           Unit tests (plus test_monitor, test_quota, test_pricing, test_dashboard, test_auto_evidence)
tools/
  live/                    Live Webots harnesses
  llm_check.py             One-request LLM provider check
  run_experiment.py        Manifest-driven experiment runner
  capture_evidence.py      Webots evidence capture utility
webots/                    Worlds, prototypes and controller assets
manifests/                 Experiment and evidence manifests
docs/                      Guides, reference pages and dated reports
benchmarks/                Benchmark summaries and results
screenshots/ metadata/     Evidence images and metadata sidecars
```

Start with the [documentation index](docs/README.md). Key references:
[architecture](docs/ARCHITECTURE.md),
[safety](docs/SAFETY.md),
[MCP tools](docs/MCP_TOOLS.md),
[evidence capture](docs/EVIDENCE_CAPTURE.md),
[implemented versus proposed features](docs/IMPLEMENTED_VS_PROPOSED.md), and
[benchmark results](benchmarks/benchmark-results.md).

## Documentation Index

### Core Architecture & Safety
- [Architecture](docs/ARCHITECTURE.md) — System components, data flow, Webots MCP bridge
- [Safety Model](docs/SAFETY.md) — Validation pipeline, vetoes, recovery behaviors
- [MCP Server](docs/MCP_SERVER.md) — Server config, stdio transport, tool registration
- [MCP Tools Reference](docs/MCP_TOOLS.md) — All 103 tools with schemas & examples

### Planning & Intelligence
- [Meta-tool System](docs/METATOOL_SYSTEM.md) — Hierarchical planning, validation, execution
- [Memory Module](docs/MEMORY_MODULE.md) — Persistent task memory, viewpoint memory
- [Command Matrix](docs/COMMAND_MATRIX.md) — Tool→method mapping, argument validation
- [Implemented vs Proposed](docs/IMPLEMENTED_VS_PROPOSED.md) — Feature status tracker

### Evidence & Verification
- [Evidence Capture](docs/EVIDENCE_CAPTURE.md) — Screenshot pipeline, camera capture, indexing
- [Fix Log (Dec 2026)](docs/FIX_LOG_20261204.md) — 69 fixes with verification evidence
- [Benchmark Results](benchmarks/benchmark-results.md) — Dated outcomes, qualifications

### Operations & Guides
- [Webots Source Install](docs/WEBOTS_SOURCE_INSTALL.md) — ucrt64 build, dependencies
- [Viewpoint System](docs/VIEWPOINT_SYSTEM.md) — Camera management, visual servoing
- [Human Controller](docs/HUMAN_CONTROLLER.md) — Pedestrian model, human-robot interaction
- [Release Evidence](docs/RELEASE_EVIDENCE_20261026.md) — v1.0.0 validation package

### Phase Reports (Chronological)
- [Phase 1: Evidence Audit](docs/PHASE1_EVIDENCE_AUDIT.md)
- [Phase 2: Navigation](docs/PHASE2_NAVIGATION.md)
- [Phase 9: Research](benchmarks/reports/PHASE9_RESEARCH_REPORT.md)
- [Phase 10: Memory](benchmarks/reports/PHASE10_MEMORY_REPORT.md)
- [Phase 12: Integration](docs/PHASE12_INTEGRATION_REPORT.md)
- [Phase 13: Human](docs/PHASE13_HUMAN_REPORT.md)
- [Phase 14: Meta-tool](docs/PHASE14_METATOOL_REPORT.md)
- [Phase 16: Visual Clarity](docs/PHASE16_VISUAL_CLARITY_REPORT.md)
- [Phase 17: Research Upgrades](docs/PHASE17_RESEARCH_UPGRADES_REPORT.md)
- [Phase 18: Viewpoint Memory](docs/PHASE18_VIEWPOINT_MEMORY_CONTROLLER.md)
- [Phase 19: Safe Voice Launch](docs/PHASE19_SAFE_VOICE_LAUNCH.md)
- [Phase 20: Closed Loop](docs/PHASE20_CLOSED_LOOP.md)
- [Phase 21: Scene Experiments](docs/PHASE21_SCENE_EXPERIMENTS.md)

## Limitations

<details>
<summary><strong>Click to expand known limitations & open issues</strong></summary>

- 🔴 **Research prototype only** — not production or safety-certified
- 🔴 **Predefined house map** — no general-purpose visual recognition, SLAM, or physical NAO control
- 🟡 **Navigation** — can be vetoed or fail; selected scenarios ≠ all routes/poses
- 🟡 **Persistent memory** — optional/advisory; does not replace observations or safety validation
- 🟡 **Specialist coordination** — limited; not autonomous multi-robot collaboration
- 🟡 **Known open issues** (see [Fix Log](docs/FIX_LOG_20261204.md)):
  - Getting up from lying on back fails (#20)
  - Transfer failures untraced: #50 (camera didn't confirm placed box), #51 (commanded turn didn't turn)
  - Settle retry (#49) and provider-400 resample (#47) verified offline only
- 🟡 **Not demonstrated live:** unmapped obstacle detour, voice input, plan repair/replanning, YOLO detection
- 🔴 **ROS 2 not integrated** — robot runs in Webots only via controller API; ROS 2 planned future work
- 🟡 **Live evidence is scenario-specific** — tests/tool coverage ≠ exhaustive validation

</details>

For detailed implementation status and planned work, see [Implemented vs Proposed](docs/IMPLEMENTED_VS_PROPOSED.md).

---

## Citation

If you use ORBIT ROS in research, please cite:

```bibtex
@software{orbit_ros_2026,
  title = {ORBIT ROS: Safety-Gated Humanoid Robotics in Webots},
  version = {1.0.0},
  year = {2026},
  author = {Md Akib Rasel},
  url = {https://github.com/mdakibrasel/ORBIT_ROS}
}
```

## License

MIT License — see [LICENSE](LICENSE) for details.
