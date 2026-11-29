# ORBIT-ROS: start here (Windows, VS Code, Webots)

1. Install Python 3.10+ and Webots R2025a. The one-click script does not install these applications.
2. In Windows Explorer, right-click `START_STOP_ORBIT.ps1` and choose **Run with PowerShell**. Choose **Yes** to start or **No** to stop. On
   the first start it creates `.venv`, installs
   dependencies, runs the non-live tests, creates your private **`.env`**, starts Webots, and opens this folder in VS Code when the `code`
   command is available. Keep Webots open. No API key is required just to run the simulation. You do not need to run helper scripts in
   `tools` yourself.
3. Install the recommended VS Code extensions when prompted.
4. **API keys:** open `.env` (`code .env`) and paste your keys after the `=` signs, for example `GEMINI_API_KEY=...`. Save. Never share this file;
   `.gitignore` keeps it out of Git. Check it with `python check_env.py` (shows set/missing, never the key).
   The Webots run needs **no key**; keys are only for live-LLM runs.
5. Allow the **ORBIT: Live controller terminal** automatic task if VS Code asks. It shows Webots startup status, every MCP robot command
   and result, and each guarded low-level motion step.
   If the terminal does not appear in an already-open workspace, run **Terminal: Run Task** > **ORBIT: Live controller terminal**.
   Use VS Code Agent chat; workspace MCP autostart starts `orbit-nao-webots` when chat needs the NAO tools. If it does not start, use
   **MCP: List Servers** > `orbit-nao-webots` > **Start Server**.
6. To stop, right-click `START_STOP_ORBIT.ps1` and choose **Run with PowerShell**, then choose **No**. Alternatively use
   `.\START_STOP_ORBIT.ps1 -Mode stop`. It stops this project's MCP/Webots processes and verifies port 1235 is free.
7. **Talk to and test the live NAO (MCP):** with Webots open and the MCP server running, use VS Code Agent mode. To verify the live
   connection and robot without an AI app, run:
   `.\.venv\Scripts\python.exe orbit_mcp_server.py --selftest --robot nao --sim webots`
   It must end with **`SELF-TEST PASSED`**. Historical runs exercised 49 tools; the current registry contains 81 tools and is not
   represented as fully live-verified by one historical capture.
   The retired TurtleBot Webots controller is not used.

### Verify / troubleshoot (verified 2026-10-27)
* **Start Webots:** `.\START_STOP_ORBIT.ps1 -Mode server` (finds `webots.exe` via `WEBOTS_HOME`/PATH/default folders; refuses a 2nd instance; opens the
  house on controller port **1235**). If "webots.exe not found", set `WEBOTS_HOME=<your Webots folder>` in `.env`.
* **Stop cleanly:** before closing VS Code, stopping the application, or closing Webots, run
  `powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\START_STOP_ORBIT.ps1 -Mode stop`.
  It stops only ORBIT processes from this repository, waits for them to exit, and verifies that controller port **1235** is free.
  On Windows, the venv `python.exe` may appear as a parent of the actual Python runtime in Task Manager; this is one launcher/runtime
  pair, not a second MCP controller. Webots must remain the only process listening on controller port **1235**.
* **Consecutive natural-navigation / Home-Base / no-teleport live check:** with Webots open,
  `.\.venv\Scripts\python.exe tools/live/consecutive_live.py` (one persistent connection drives go-to-room sequences,
  `return_to_start`, and a `run_plan ... finish:start`; writes `results_live/consecutive_<ts>/trace.jsonl`). Verified: connection
  persisted across 7 commands, pose preserved between commands, Home/Base returned only when requested, 0 teleports/resets.
* **Code checks (no Webots):** `.\.venv\Scripts\python.exe -m pytest -m "not live" -q` → 623 passed, 2 skipped.
* **One extern controller at a time:** run either the MCP server/chat OR the standalone benchmark, not both (both own the NAO on 1235).
* **Voice control:** after configuring `GROQ_API_KEY` and `GROQ_MODEL`, run
  `.\START_STOP_ORBIT.ps1 -Mode voice -Provider groq -Language bn` for Bengali, or omit `-Language` for automatic detection.
  Voice mode refuses to start while this checkout's MCP controller is already running and routes accepted commands through plan validation and the safety guard.

**Real models (v0.10):** after step 3, run `python preflight_llm.py --planner groq --model openai/gpt-oss-120b` and send me the output.
Then follow `docs/REAL_MODEL_RUNBOOK.md` (pilot with `--limit 20`, then the main run). VS Code: F5 entries 8-10.
