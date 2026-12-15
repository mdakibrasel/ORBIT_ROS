# Changelog

## Unreleased (2026-12-15)
- Code, tests and live tools of 9-15 December 2026 (placement and pickup yaw, box drop handling, plan-repair drift guard,
  scene graph, run queue, detector training tools); offline suite 855/855.
- Repository layout: the three main entry points (`orbit_mcp_server.py`, `orbit_chat.py`, `orbit_webots.py`) and the
  launcher stay at the top level. The other clients and utilities moved to `scripts/` (`check_env.py`, `voice_chat.py`,
  `orbit_dashboard.py`, `gemini_mcp_autonomous.py`, `gemini_mcp_readonly.py`, `groq_mcp_autonomous.py`): run them as
  `python scripts/<name>.py`. Dated phase and audit reports and `TASKS.md` moved to `docs/archive/`; the spatial-oracle
  trial results moved to `results/spatial_oracle/`. Links were updated.
- Evidence images now live in the central `screenshots/` folder; `evidence/` keeps the index and the logs.
- README: duplicate gallery images removed; whole-house top-down plan added.

## Documentation update (2026-12-14, after 1.0.2)
- Added the Zenodo DOI to the README and `CITATION.cff`.
- README corrections: plan-and-execute used 52 % more tokens than stepwise calling, not 62 % (one trial without token data had
  been averaged as zero); the detector score is mAP50 0.803, because the earlier 0.795 belonged to weights that were overwritten.
- README: added the live detector check, live commands in four languages and the plan-repair attempts of 14 December 2026.
- Added a correction note for the token totals of the 13-language planning test (the 65 of 65 result is unchanged).

## 1.0.2 (2026-12-14)
- README: added the results of 8-10 December 2026 (obstacle detour, 16-route box runs, whole-house cleaning, voice, object
  recognition, 13-language planning) and the comparison of stepwise calling with plan-and-execute; corrected the lists of
  limitations and of what is not shown. Robot code is unchanged.
- Added the recorded summaries behind these results to `results_experiments/`.
- The Groq organisation ID in the error texts of seven LLM trial logs is replaced by `org_REDACTED`; nothing else in them changed.
- README names Webots as the source of the motion files. `CITATION.cff` has an abstract.

## 1.0.1 (2026-12-14)
- `requirements.txt` now lists `psutil`, which `orbit_webots.py` needs to check and stop Webots.
- `configs/tool_manifest.lock` matches the released tools again; it had listed a tool that is not in the release.
- The non-live test workflow passes on GitHub: one test no longer depends on the form of the Windows temporary path.
- Added `CONTRIBUTING.md`, `SECURITY.md` and a bug report form.

## Unreleased
- NAO-only cleanup: removed the World2D/TurtleBot benchmark (`orbit_ros/benchmark2d`), the PEL package (`orbit_ros/pel`; pricing is now
  `orbit_ros/pricing.py`, the tool-argument types `orbit_ros/nao/toolspec.py`), `orbit_ros/nao/mcp_bridge.py`, `tools/legacy`, `examples/`,
  `preflight_llm.py` (use `tools/llm_check.py`), their tests, configs and docs. `orbit_mcp_server.py --robot` accepts only `nao`.
- Terminal and file monitoring (`orbit_ros/monitor.py`), a five-status test report (`orbit_ros/test_report.py`), LLM token and quota
  tracking (`orbit_ros/quota.py`, `python -m orbit_ros.quota`), port selection with fallback and discovery (`orbit_ros/ports.py`).
- 3D-view zoom: the user's own zoom/pan is respected while tracking, `camera(zoom, at=[x, y, z])` zooms toward a point and keeps it under
  the cursor, a zoom without a mode keeps the current framing (fix log #56-#58).
- Display camera: the tracked robot is centred in the part of the view left of the device overlays (#61); `camera {mode: "free"}`
  hands the view to the Webots mouse controls (right drag pan, left drag rotate, wheel zoom) and ORBIT stops moving it, also
  across commands and `load_scene`; `follow` resumes tracking (#62). Live check `tools/live/camera_free_live.py`.
- Several API keys per provider (`GROQ_API_KEY`, `_2` ... `_9`, `orbit_ros/keyring.py`) with automatic failover on a rejected key,
  an exhausted daily quota (all keys of the same account rest), a rate limit or a provider error; usage and limits are stored
  per key and every key change is logged (#63). `tools/llm_check.py --all-keys` and `--failover` check them.
- Monitoring: the quota alarm names the key and the other configured keys; the start-up quota list shows only configured keys;
  planner LLM calls and key changes are counted in the run summary (#64).
- `orbit_webots.py start --port N` no longer returns or replaces an ORBIT Webots running on another port (#65).
- World file loads without errors or warnings: the unsupported `solid` field is no longer written into IndexedFaceSets
  (frying pan, dock rings; geometry unchanged) and the six fill lights use quadratic attenuation fitted to their former
  look (#67, #68). `tools/webots_console_log.py` records Webots' own console output while the world loads.
- `tools/cost_table.py` builds the report's cost table from the cost-experiment folders.
- **Default controller port is now 21235** (was 1235, which lies in this machine's dynamic port range 1024-15000; Webots
  silently moves to the next port when another program listens on the one asked for). The launchers check the port Webots
  really listens on and restart on a free one if it moved; `port_risk` warns about a risky configured port; the experiment
  runners use `orbit_webots.start`; `uses_port_1240` was removed from `connection_status`. A session whose Webots closed
  now reports RESTART_REQUIRED instead of hanging (#69-#71). Live check `tools/live/port_isolation_live.py` (27/27),
  occupation study `tools/live/port_collision_live.py`. Set `WEBOTS_CONTROLLER_URL` or `ORBIT_WEBOTS_PORT` only to override.
- Lighting: the bedroom and bathroom fill lights sat 0.35 m above the ceiling lights and washed out their shadows; removed,
  ceiling intensities raised (bedroom shadow depth 0.193 -> 0.411, bathroom ~0 -> 0.318; `tools/live/shadow_probe_live.py`, #72).
- Charging dock redesigned (gunmetal base, three angled modules, segmented RGB arc rings, black contact disc with gold pins);
  the RGB glows in every state, including standby and before a session connects; the NAO chest LED glows cyan when idle (#73).
- Station dashboard (#74, #75): the monitor keeps its original size (0.40 x 0.25 m, 512 x 320 px; #74 had enlarged it, #75
  restored it; the layout is drawn at 768 x 480 and reduced 1.5x) and shows a robot operations dashboard built only from real state: battery and charging, dock link heartbeat, the MCP server's tools, the
  command with its arguments, elapsed time and measured progress, the returned result and message, and the latest full test
  run with the tests naming the tool (`orbit_ros/nao/regression.py`). Faults are shown only when measured (robot fallen, dock
  service exception, no update from the session while simulated time runs); a clean shutdown shows "session closed".
  Live check `tools/live/dashboard_live.py` (15/15 on the restored screen, `dashboard_20261207T191957Z`).
- Home dock: the station no longer shows `task_received` while the robot is idle (#55); the MCP server says plainly when the dock service is
  off (`ORBIT_HOME_DOCK=0`).
- Reorganized the repository layout. The live NAO stack moved to `orbit_ros/nao/` (`humanoid`, `house`, `mcp_server`, `mcp_bridge`, `nao_memory`,
  `viewpoint`, `room_requests`, `robot_agents`, `evidence`, `experiment_manifest`, `screenshot`, `sim_select`, `webots_env`); the legacy 2D benchmark
  and research modules moved to `orbit_ros/benchmark2d/`; `pel/`, `metatool/`, `env_config.py` and `llm.py` are unchanged. Imports change from
  `orbit_ros.humanoid` to `orbit_ros.nao.humanoid` (and likewise for every moved module). Restart any running MCP server after updating.
- Moved the legacy root scripts (`run_spatial`, `run_v08`, `run_embodiment`, `run_webots_c1`, `analyze_spatial`, `compare_runs`,
  `failure_taxonomy`, `conformance`, `orbit_bridge`) to `tools/legacy/`; run them from the repository root, for example
  `python tools/legacy/run_spatial.py --help`.
- Grouped the tests into `tests/nao/`, `tests/metatool/`, `tests/pel/` and `tests/benchmark2d/`.
- Added a GitHub Actions workflow for the non-live tests, a documentation index (`docs/README.md`), a restructured README with a contents list,
  safety and limitations sections, and `.gitignore` entries for generated result folders.
- Fixed `patrol_rooms` to accept omitted rooms and corrected its boolean argument schema. Updated the robot-tool manifest; the
  omission fix was live-verified on a real-time four-room patrol starting at the living-room entry.
- Corrected MCP coordinate and patrol schemas and validation of no-go zones, memory limits, benchmark paths, report sections,
  coordinator instructions and plan arguments. Selected live checks passed after an MCP restart; other cases remain software-tested.
- Added fail-closed Webots recovery: interrupted calls are marked non-retryable, the MCP process exits after returning the error, and the next launcher start attaches at the current pose with motion locked until explicit `load_scene`.
- Added automatic, bounded MCP/Webots recovery: the launcher restarts the controller without relying on the MCP host and restarts only the matching ORBIT world if port 1235 is closed. A Webots restart resets the simulation; unrelated Webots processes are never stopped.
- Added `connection_status` recovery diagnostics and a launcher recovery marker; no zero-drop guarantee is claimed.

## 0.16.5
- Startup optimization (VS Code launch): `run.ps1` replaced the fixed `Start-Sleep -Seconds 8` after launching Webots with a fast
  TCP readiness poll on controller port 1235 (≈40 ms probe, 150 ms interval, 60 s budget). It returns the instant Webots is ready and
  skips the launch when Webots is already running. This is faster on a warm machine and fixes a cold-start race: a fresh Webots here
  needed ~13 s to open port 1235, so the old 8 s sleep under-waited and the server connected before the house was ready. Measured live
  2026-10-26: port 1235 ready in 13.2 s; warm socket probe ≈40 ms (vs ≈380 ms for `Get-NetTCPConnection`).
- Added `--health-check` to `orbit_mcp_server.py`: a fast, **non-connecting** readiness probe for NAO+Webots (checks the port listener
  without taking the controller slot). Exit 0 = ready, 2 = not ready. Safe to run while the server/AI client owns the controller.
- Deferred the `subprocess` import (only the self-test spawns a child) so it is no longer imported on the serve path; `numpy` remains
  imported lazily only when Webots actually connects. No functional change.
- Live verification 2026-10-26 (Webots R2025a): the scripted self-test ran 15 MCP commands (argument checks, safety vetoes and the
  stop-latch all fired as expected) and ended `SELF-TEST PASSED (245.2 s)`; the `--keep-alive` server held the `orbit_nao` controller on
  port 1235 after the client disconnected (logged "client closed; keeping the Webots controller connected"), confirmed across repeated
  health checks. Targeted suites `tests/test_mcp_server.py`, `tests/test_humanoid.py`, `tests/test_bridge.py`: **84 passed, 1 skipped**.
- Persistent NAO–Webots connection (keep-alive fix): `--keep-alive` now reliably holds the single `orbit_nao` extern controller after
  the AI client disconnects or a self-test finishes, instead of the process exiting and dropping the controller. The keep-alive loop
  builds the Webots backend explicitly (it no longer swallows a connection error via `hasattr`), steps the world continuously, exits
  cleanly on Ctrl+C or when Webots ends (`sup.step()` == -1), and pauses 1 s then retries on a transient error rather than busy-looping
  or crashing. Keep-alive only steps the world; it issues no motion and never bypasses the guard, the stop-latch or the call budget.
- `--keep-alive` is now part of the correct NAO+Webots client config: `--print-config` emits it, and `.vscode/mcp.json` and
  `configs/claude_desktop_config.example.json` include it, so VS Code / Claude keep the controller connected across client restarts.
- `run.ps1`: added `-Mode hold`, which opens Webots (if needed) and runs the `--keep-alive` server in that window to hold the controller
  until Ctrl+C, independent of any AI client. `-Mode server` now explains that the AI-client server uses `--keep-alive` and points to
  `-Mode hold` for a standalone persistent controller.
- Verified by code checks: `python -m pytest -q -m "not live"` -> **624 passed, 1 skipped** (2026-10-26, .venv Python 3.14).
  `--print-config` confirmed to emit `--keep-alive`. The live Webots behaviour of keep-alive is covered by the `@pytest.mark.live`
  tests / NAO benchmark and must be confirmed on a machine with Webots open (not run in this code-check environment).
- Transport change: the MCP server now connects to Webots **directly** as the single `orbit_nao` extern controller on `tcp://127.0.0.1:1235`.
  The old TCP relay (`orbit_bridge.py`, port 1240) is **retired**; no project component listens on or connects to port 1240 anymore.
  The MCP client keeps the one server process alive over stdio for the whole session (standard MCP lifetime), so the controller stays
  connected; use `--keep-alive` to keep Webots connected after a self-test ends.
- `--bridge-only` is now a deprecated no-op alias (still accepted so existing MCP configs keep working) that connects directly on 1235.
  `--direct` is likewise a deprecated no-op (direct is the only behavior). Generated client configs (`--print-config`), `.vscode/mcp.json`,
  `configs/*.example.json`, `run.ps1` and the VS Code tasks no longer reference the bridge or port 1240.
- `run.ps1 -Mode server` now just opens the Webots house; it no longer starts a relay process.
- Fixed two pre-existing test failures unrelated to the transport: restored the deleted `.gitignore` (which protects `.env`), and made
  the chat tool-count assertion derive the expected count from the registry instead of a hard-coded number.

## 0.16.4
- Added a visible NAO floor attachment that switches between vacuum and mop heads; cleaning commands accept a mode, and the selected mode is reported in status.
- Added a TV remote to the living-room coffee table.
- Corrected cleaning documentation to describe the floor attachment rather than the retired hand-wipe action.
- SQLite memory for the NAO (`recall_memory`), advisory only; sensors and the safety guard always win.
- TCP bridge (`orbit_bridge.py`, port 1240) so Webots stays connected between runs; `run.ps1` launcher.
- The Webots MCP config now requires `--bridge-only`; it uses the persistent bridge as the sole NAO controller and refuses to start a competing direct controller.
- `debug_view` (target, route, position, obstacles, task status) with a Webots text overlay.
- `plan_tasks` / `run_plan`: several rooms or objects in one job, shortest order, each step with a completion check.
- Added guarded `tour_house` (visit every room, optionally return), `clean_room` (navigate and report one-room brush coverage), and `greet` (supported hand-wave, no speech).
- Added the Webots house resident and `greet_resident` MCP command, which navigates to a safe nearby point and waves. The resident now sits on the sofa facing the television; `join_tv_watching` safely approaches the sofa and faces the screen.
- Removed the seated resident from the house and retired the resident-specific greeting command.
- Added `turn_to_object`, a local guarded command that faces a named house item without navigating to it.
- Added live benchmark scenarios for house touring, single-room cleaning and greeting; the NAO MCP self-test now exercises the greeting and safety veto.
- Live fixes: fewer false sonar vetoes, no oscillation on long walks, bridge client timeout raised to 1 h.
- The TurtleBot Webots world, controller (`orbit_c1`), `run_extern.py`, `webots_auto_repair.py`, `docs/WEBOTS_C1.md`, their VS Code entries and `-Benchmark/-Extern` flags were removed: the only Webots world is the NAO house. World2D/FakeSim research code stays.
- Removed the stale `FILE_MANIFEST.txt`.

## 0.16.3
- NAO walking: replaced Webots' `Motion` player (it reported "over" after 0.26 s) with a `.motion` file player that drives the joints directly.
- Cleaning with the hand (`WipeForehead.motion`, two passes) in `clean` and `clean_house`; automatic stand-up after a fall (up to 3 per walk).
- `go_to_object` stops next to the object itself (not the merged furniture cluster), so the sofa and desk are reached.
- The per-walk motion limit now grows with the route length (a real NAO drifts and needs about 10 motions per metre).
- `start_webots.ps1` opens `orbit_house.wbt` by default, refuses to start a second Webots, and keeps the TurtleBot worlds behind `-Benchmark`.
- New `tools/nao_benchmark.py` (22 tasks; SR, SPL, goal-conditioned success, collisions, falls) and `tools/make_oracle_baseline.py`.
- Missing Webots R2025a assets (Bed, RubberDuck, skybox textures) are completed from the official sources.
- Removed stale backups, diagnostics and old result folders; `orbit_c1.wbt` rebuilt after Webots saved `nan` values into it.
- Tests accept worlds re-saved by Webots (layout and camera pose differ) and expect 26 NAO tools.
