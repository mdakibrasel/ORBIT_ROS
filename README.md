# ORBIT ROS

**Safety-gated humanoid robotics research in Webots, operated through MCP.**

ORBIT connects AI clients to a simulated NAO humanoid in a furnished house. Its
MCP server exposes typed robot tools, while deterministic validation and safety
checks mediate robot actions. The project also includes optional language-model
clients, persistent task memory, experiment manifests, and evidence capture.

![Webots house environment with the NAO robot](screenshots/01_Webots_Environment/20261124T074638Z_live_retry_webots.png)

*The screenshot shows the Webots environment; it is not evidence that a task completed.*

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

- **Simulation:** Webots R2025a with the bundled NAO house world.
- **Control:** MCP over stdio, connected to the Webots external controller on
  `127.0.0.1:1235`.
- **MCP tools:** 83 in the registry checked for this README refresh: 39 robot
  tools and 44 session, planning, diagnostics, research, and evidence tools.
- **Clients:** VS Code Agent, local text chat, and optional voice input.
- **Providers:** Gemini, Groq, Cerebras, OpenRouter, and OpenAI, subject to
  provider/model configuration. Webots control does not require an API key.
- **Platform:** Windows and PowerShell.

Tool counts can change as the registry evolves. Inspect the active MCP server's
tool list for its current inventory.

## Features

- Guarded navigation, room and object interaction, cleaning, and robot status.
- Task planning, execution monitoring, verification, and bounded cancellation.
- Optional SQLite memory for task experience and retrieval.
- Map-based room semantics and scene state.
- Specialist coordination that remains subject to the existing robot guard.
- Reproducible experiment manifests and timestamped results.
- Webots screenshots, metadata sidecars, and session reports.

### Research directions

| Direction | Current status |
| --- | --- |
| Closed-loop planning and replanning | Implemented; plans can be validated, executed, monitored, and repaired within configured limits. Safety checks can still reject or stop execution. |
| Structured scene semantics | Implemented using the predefined house map and available robot state. This is not general-purpose image understanding. |
| Persistent memory | Optional SQLite memory is implemented for task records and advisory retrieval. Current observations and safety checks remain authoritative. |
| Multi-agent collaboration | Limited implementation. Specialist roles can coordinate recommendations; this is not multi-robot autonomy. |

See [implemented versus proposed features](docs/IMPLEMENTED_VS_PROPOSED.md)
for scope and status details.

## Architecture

![ORBIT ROS architecture](docs/assets/orbit_architecture.svg)

Robot actions are validated before execution and checked against the
deterministic safety layer. The simulator remains a simulation: these checks
are not a safety certification for a physical robot.

## Quick start (Windows)

### Requirements

- Windows 10 or later
- Python 3.10 or later
- Webots R2025a
- VS Code to use the included workspace MCP configuration

## Get the source and install

The ORBIT source is a Git repository containing the NAO house world,
Python/MCP controller, custom Webots PROTOs, launch scripts, tests, and
documentation. It is **not** a copy of the Webots application or the full
Webots engine source tree.

### Option A: download a release

1. Open the [GitHub Releases page](https://github.com/mdakibrasel/ORBIT_ROS/releases).
2. Download the latest source archive (`Source code (zip)` or the ORBIT release
   ZIP if one is attached).
3. Extract the archive to a normal local folder, for example:

   ```text
   C:\Users\your-name\Projects\ORBIT_ROS
   ```

4. Do not run ORBIT from an archive without extracting it, or from
   `C:\Windows`, `C:\Program Files`, or another protected folder.

### Option B: clone with Git

```powershell
git clone https://github.com/mdakibrasel/ORBIT_ROS.git
cd ORBIT_ROS
```

Git is only needed for cloning and updates. You do not need to clone or install
the Webots engine source under `C:\Users\...\Webots_R2025a_source`.

### Install Webots and ORBIT

1. Install [Webots R2025a](https://github.com/cyberbotics/webots/releases/tag/R2025a)
   for Windows.
2. Install Python 3.10 or later and add Python to `PATH`.
3. Open the extracted/cloned ORBIT folder in PowerShell.
4. Run:

   ```powershell
   .\START_STOP_ORBIT.ps1 -Mode setup
   ```

   Setup creates `.venv`, installs `requirements.txt`, creates `.env` from
   `.env.example`, discovers Webots, and runs the non-live test suite.
5. Start:

   ```powershell
   .\START_STOP_ORBIT.ps1 -Mode start
   ```

The first Webots world in this project is:

```text
webots\worlds\orbit_house.wbt
```

You can open it manually in Webots, or let `-Mode start` open the configured
world. Custom project assets are in:

```text
webots\protos\OrbitPBRMaterial.proto
webots\protos\CleaningBrush.proto
webots\controllers\
webots\motions\
```

The standard Webots installation already supplies the NAO PROTO and the
furnished-object PROTOs referenced by `orbit_house.wbt`. No separate
`Webots_R2025a_source` checkout is required.

### Install and launch

1. Install Python and Webots. The [Webots R2025a release](https://github.com/cyberbotics/webots/releases/tag/R2025a)
   provides the Windows installer.
2. Open this repository folder in PowerShell and prepare the environment:

   ```powershell
   .\START_STOP_ORBIT.ps1 -Mode setup
   ```

   This creates `.venv` if needed, installs Python dependencies, creates `.env`
   if it is missing, and runs the non-live test suite. It does not install
   Python or Webots.
3. Start Webots and open the project in VS Code:

   ```powershell
   .\START_STOP_ORBIT.ps1 -Mode start
   ```

   The launcher starts Webots and opens VS Code when the `code` command is
   available. The workspace MCP configuration starts
   `orbit-nao-webots` when the server is requested.
4. In VS Code Agent chat, call:

   ```text
   Call connection_status
   Call get_pose
   ```

   On a fresh session the first robot call initializes the default scene at its
   entry pose. Check the returned status and the visible Webots scene before
   requesting movement.
5. To stop this checkout's MCP controller and Webots:

   ```powershell
   .\START_STOP_ORBIT.ps1 -Mode stop
   ```

`-Mode stop` stops both MCP and Webots for this checkout; it is not an
MCP-only restart. To restart only MCP, use **MCP: List Servers** in VS Code.

## Creating a Webots controller

A Webots `controller` field names a controller directory, not a source file.
For a new controller, create a matching directory and source file:

```text
webots\controllers\<controller_name>\<controller_name>.py
```

For example, `webots\controllers\my_controller\my_controller.py` can start
with this Python controller loop:

```python
from controller import Robot

robot = Robot()
time_step = int(robot.getBasicTimeStep())

# Use device names defined by this robot's model.
# motor = robot.getDevice("motor_name")
# motor.setPosition(float("inf"))
# motor.setVelocity(1.0)

while robot.step(time_step) != -1:
    # Read sensors and update actuators here.
    pass
```

For a C controller, use
`webots\controllers\<controller_name>\<controller_name>.c` and a `Makefile`
that includes Webots' `resources/Makefile.include`, following the existing
`television_switch_on` or `laptop_switch_on` examples. Keep any images or other
files the controller loads in that controller directory.

Assign the controller on the relevant `Robot` node or PROTO:

```vrml
Robot {
  name "example_robot"
  controller "<controller_name>"
  # controllerArgs [ "optional" "arguments" ]
  # supervisor TRUE  # only when the controller needs Supervisor access
}
```

Replace the example controller name with the directory name. `controllerArgs`
is optional; use it only to pass arguments to the controller. Set
`supervisor TRUE` only if the source uses Webots' `Supervisor` API. For C,
build with Webots' **Build** command. Run the world and check the Webots
console for controller startup errors. Prefer querying the world's basic time
step (`wb_robot_get_basic_time_step()` in C or `getBasicTimeStep()` in Python)
over hard-coding a period.
When using the Supervisor API in Python, import and instantiate `Supervisor()`
instead of `Robot()`.

In this repository, `orbit_house.wbt` is generated from
`orbit_ros\nao\house.py`. If changing the generated world, edit the generator
and run `python .\tools\make_house_world.py`; do not edit the generated world
directly.

### ORBIT NAO uses an external controller

The main NAO is intentionally different: the generated
`webots\worlds\orbit_house.wbt` sets `controller "<extern>"` and
`supervisor TRUE`. Its controller code is the Python MCP server and
`WebotsNao` backend in this repository; it is not a source file under
`webots\controllers`. Keep this setting and start Webots with
`.\START_STOP_ORBIT.ps1 -Mode server`, then connect one MCP client. Do not
assign a second controller to the NAO; Webots permits only one external
controller owner at a time.

## Manual operation guide

Choose one of the following controller modes. Only **one** live controller
owner may connect to Webots at a time:

- VS Code Agent MCP
- `START_STOP_ORBIT.ps1 -Mode hold`
- Local text chat
- Local voice chat
- A live benchmark or live command harness

Start Webots before opening another controller:

```text
webots\worlds\orbit_house.wbt
```

Press **Play** in Webots and wait for the `orbit_nao` controller to be ready.
Do not open a second Webots process or start a second controller in parallel.

### Option 1: VS Code Agent MCP

This is the recommended graphical interface.

1. Start Webots manually, or start only the Webots process:

   ```powershell
   .\START_STOP_ORBIT.ps1 -Mode server
   ```

2. Open this project in VS Code.
3. Open **MCP: List Servers** and start `orbit-nao-webots`.
4. Open Agent chat.
5. Verify the controller:

   ```text
   Call connection_status
   Call get_status
   Call get_pose
   ```

6. Send a small motion and verify the returned pose against Webots:

   ```text
   Call walk_forward with steps=1
   Call get_pose
   ```

7. Test turning and navigation separately:

   ```text
   Call turn with direction=left and degrees=60
   Call get_pose
   Call go_to_room with room=kitchen
   Call get_status
   Call get_pose
   ```

Do not issue another motion while a long navigation or cleaning action is still
running. Compare the Agent-chat pose with the visible NAO pose after every
step.

To restart MCP only:

1. Open **MCP: List Servers**.
2. Stop `orbit-nao-webots`.
3. Start `orbit-nao-webots` again.

Do not use `-Mode stop` for an MCP-only restart because it also stops Webots.
Call `load_scene` after a connection recovery or if the robot stop latch must
be cleared.

### Option 2: Persistent MCP server in PowerShell

This mode keeps a live MCP controller attached in a terminal while Webots
remains open:

```powershell
.\START_STOP_ORBIT.ps1 -Mode hold
```

Keep the terminal open. Stop `hold` with `Ctrl+C` before starting VS Code MCP,
text chat, voice chat, or a live harness.

You can also start the MCP protocol server directly:

```powershell
.\.venv\Scripts\python.exe .\orbit_mcp_server.py --robot nao --sim webots --keep-alive
```

The direct server normally waits for an MCP JSON-RPC client on stdin. It is
therefore intended for MCP clients or protocol smoke tests, not interactive
robot commands typed by a person.

### Option 3: Terminal text chat

Text chat is available without VS Code Agent. Stop VS Code MCP first, then
open one PowerShell terminal in the project root.

Configure a provider in `.env`, then start one of the chat clients:

```powershell
# Groq
.\START_STOP_ORBIT.ps1 -Mode chat -Provider groq

# Gemini
.\START_STOP_ORBIT.ps1 -Mode chat -Provider gemini

# Another OpenAI-compatible provider
.\START_STOP_ORBIT.ps1 -Mode chat -Provider cerebras
.\START_STOP_ORBIT.ps1 -Mode chat -Provider openrouter
.\START_STOP_ORBIT.ps1 -Mode chat -Provider openai
```

Example typed requests:

```text
go to the kitchen
turn left 60 degrees
look around
take a room snapshot of the kitchen
stop the robot
```

If the launcher reports that an MCP controller already exists, stop the VS
Code MCP server or the existing `hold` process before starting chat. Press
`Ctrl+C` to exit text chat.

An optional model override can be supplied for one chat process:

```powershell
.\START_STOP_ORBIT.ps1 -Mode chat -Provider groq -Model openai/gpt-oss-120b
```

The selected provider and model must exist in the configured account.

### Option 4: Terminal voice chat

Voice chat uses the Windows microphone, Groq transcription, and the project's
MCP server. Stop every other live controller first and configure
`GROQ_API_KEY`.

Automatic language detection:

```powershell
.\START_STOP_ORBIT.ps1 -Mode voice -Provider groq
```

Language hint examples:

```powershell
# Bengali
.\START_STOP_ORBIT.ps1 -Mode voice -Provider groq -Language bn

# Turkish
.\START_STOP_ORBIT.ps1 -Mode voice -Provider groq -Language tr

# Hungarian
.\START_STOP_ORBIT.ps1 -Mode voice -Provider groq -Language hu
```

Press Enter when the recording is complete. Voice mode supports normal natural
language only after the server-side provider has been configured:

```text
ORBIT_PROVIDER=groq
GROQ_API_KEY=...
GROQ_MODEL=...
```

Use `Ctrl+C` to stop voice chat. Voice mode currently requires live Webots and
cannot use `-Fake`.

### Option 5: Direct MCP protocol commands

You can use a compatible MCP client or Agent host instead of VS Code. The
server entry point is:

```powershell
.\.venv\Scripts\python.exe .\orbit_mcp_server.py --robot nao --sim webots --keep-alive
```

In a separate tool that implements an MCP client, provide this same command and
the project working directory. Call tools through the MCP protocol; do not type
JSON-RPC JSON directly in a normal PowerShell prompt.

Useful direct MCP calls include:

```text
Call connection_status
Call get_pose
Call get_status
Call house_info
Call walk_forward with steps=1
Call walk_backward with steps=1
Call turn with direction=left and degrees=60
Call side_step with direction=right
Call go_to_room with room=kitchen
Call go_to_object with name=fridge
Call turn_to_object with name=television
Call look
Call look_around
Call search_visible_object with name=fridge
Call room_snapshot with room=kitchen
Call clean_room with room=kitchen, pattern=quick, and mode=vacuum
Call stop_robot
Call load_scene with scene=living_room
```

`room=kitchen` is also the canonical value for the dining area.

### Manual environment setup

Use this instead of `-Mode setup` if you prefer to create the Python
environment yourself:

```powershell
python --version
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install --upgrade pip
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
if (-not (Test-Path .env)) { Copy-Item .env.example .env }
```

If Webots is installed outside its default location, set `WEBOTS_HOME` in
`.env`. Never commit or share `.env`; it may contain private credentials.

## Connect to MCP

The repository includes `.vscode/mcp.json`. Open the repository root in VS
Code, open **MCP: List Servers**, and start `orbit-nao-webots` if it has not
started automatically. The server is configured to launch through
`START_STOP_ORBIT.ps1 -Mode mcp`.

For a persistent terminal-owned controller instead of VS Code MCP:

```powershell
.\START_STOP_ORBIT.ps1 -Mode hold
```

Use **only one controller owner at a time**. Do not run VS Code MCP, `hold`,
local chat or voice, a live benchmark, or another live harness concurrently
against the same Webots controller.

To check whether Webots is listening on the controller port:

```powershell
.\START_STOP_ORBIT.ps1 -Mode health
```

This port check is a readiness check; it does not by itself prove that MCP can
control the robot.

## Robot commands

The house uses four canonical room names: `living_room`, `kitchen`, `bedroom`,
and `bathroom`. The dining area is part of the kitchen. `house_info` returns
the mapped rooms, aliases, entry points, and furniture.

Example requests in VS Code Agent chat:

```text
Go to the kitchen and look around.
Turn left 60 degrees.
Take a room snapshot of the kitchen.
Clean the kitchen.
Return safely to home.
```

For direct MCP tool calls, send one at a time:

```text
Call go_to_room with room=kitchen
Call turn with direction=left and degrees=60
Call clean_room with room=kitchen, pattern=quick, and mode=vacuum
Call stop_robot
Call load_scene with scene=living_room
```

For long-running actions, use `start_task` and poll `get_task_status`; an
accepted task is not proof that it completed. Review the final status and pose.
`cancel_task` requests cancellation at a safe motion boundary. `resume_task`
clears the cancellation latch; it does not replay the cancelled task.

### Perception and mapping limits

The house map is predefined. Navigation and scene descriptions use map and
simulator state; the `look` tool can return an actual Webots camera image, but
the system does not provide general-purpose visual recognition or SLAM.
`describe_view` and `search_visible_object` use map-based visibility, not
camera-image recognition.

## Language-model clients

No provider key is needed for Webots-only MCP control. To use a local language
model client, copy `.env.example` to `.env` and set the key and model for the
provider. The local text client supports Gemini and the OpenAI-compatible
providers Groq, Cerebras, OpenRouter, and OpenAI. Model availability and
account limits depend on each provider.

Example `.env` entries:

```text
GEMINI_API_KEY=...
GEMINI_MODEL=...
GROQ_API_KEY=...
GROQ_MODEL=...
```

Use `check_env.py` to check configuration without printing key values. To list
available models or check provider access, use `preflight_llm.py`:

```powershell
.\.venv\Scripts\python.exe check_env.py
.\.venv\Scripts\python.exe preflight_llm.py --planner groq --list-models
.\.venv\Scripts\python.exe preflight_llm.py --planner groq --skip-episode
```

Replace `groq` with `gemini`, `cerebras`, `openrouter`, or `openai` as
appropriate. A preflight request verifies provider access; it does not verify
robot control.

Start local text chat, for example:

```powershell
.\START_STOP_ORBIT.ps1 -Mode chat -Provider groq
```

Stop the VS Code MCP server before starting local chat or voice; they start
their own controller session.

Voice input uses the Windows PC microphone, not a microphone on the NAO. The
included voice flow uses Groq for transcription and therefore requires
`GROQ_API_KEY`:

```powershell
.\START_STOP_ORBIT.ps1 -Mode voice -Provider groq
.\START_STOP_ORBIT.ps1 -Mode voice -Provider groq -Language bn
```

Omit `-Language` for automatic transcription language detection. The voice
client's provider/model and the server-side planning provider are configured
separately; set `ORBIT_PROVIDER` and the matching model in `.env` when you need
to select the planning provider.

## MCP tools

The current registry exposes 83 uniquely named tools: 39 robot tools and 44
session/planning/diagnostic/research/evidence tools. The server generates
robot tool schemas from the runtime registry; the active client's MCP tool list
is the authoritative inventory.

Tool categories include:

- **Navigation and motion:** `go_to_room`, `go_to_object`, `walk_forward`,
  `turn`, `return_to_start`, `safe_patrol`
- **Perception and state:** `look`, `describe_view`, `get_pose`, `get_map`,
  `get_robot_health`
- **Cleaning:** `clean_room`, `clean_corners`, `pause_cleaning`,
  `verify_cleaning`
- **Planning and tasks:** `preview_task`, `plan_and_execute`, `start_task`,
  `get_task_status`, `cancel_task`
- **Research and evidence:** `search_github`, `search_arxiv`,
  `search_crossref`, `capture_evidence`, `task_certificate`,
  `export_session_report`

Research searches require internet access; GitHub may rate-limit
unauthenticated requests. `generate_research_report` writes local report files.
See the [full MCP tool reference](docs/MCP_TOOLS.md).

## Safety and recovery

- Invalid arguments and unsafe actions are rejected before execution.
- Motion is checked against mapped house bounds, known obstacles, no-go zones,
  stop state, and other tool-specific preconditions.
- Multi-step tasks can have completed earlier actions before a later step is
  rejected; inspect task results and the final pose.
- `stop_robot` latches the stop state until `load_scene`.
- After controller connection loss, do not blindly retry the interrupted
  action. Restore the MCP connection and verify status before continuing.

See the [safety model](docs/SAFETY.md) for the scope and limitations of these
checks.

## Experiments and evidence

### Run a manifest

The repository includes example experiment manifests under `manifests/`.
For example:

```powershell
.\.venv\Scripts\python.exe .\tools\run_experiment.py .\manifests\live_webots_kitchen_navigation.json
```

The example uses live Webots. Stop any other controller owner before running
it. Trial records are written under `results_experiments/`. For a software-only
trial, use a manifest whose `scenario.sim` is `fake`.

### Capture Webots evidence

Standalone evidence commands create their own Webots controller session. Stop
VS Code MCP, local chat, and other controller owners first.

Capture a screenshot:

```powershell
.\START_STOP_ORBIT.ps1 -Mode capture -Category 01_Webots_Environment -Scenario startup
```

Capture a guarded tool task with before/after evidence:

```powershell
.\START_STOP_ORBIT.ps1 -Mode evidence-task -Scenario kitchen_navigation `
  -StartRoom living_room -Tool go_to_room -ArgsJson '{"room":"kitchen"}'
```

Evidence and metadata are organized under `screenshots/`, `metadata/`, and
`results_*` directories. Some generated result directories are Git-ignored and
are not included in a fresh clone. See the [evidence capture guide](docs/EVIDENCE_CAPTURE.md)
for watch mode, export, and event-driven capture.

## Testing and verification

### Automated software tests

The tests do not require a live robot:

```powershell
.\.venv\Scripts\python.exe -m pytest -m "not live" -q
```

The Windows GitHub Actions workflow runs the same non-live test selection on
pushes, pull requests, and manual dispatch, using Python 3.14.

**Local verification on 2026-11-28:** `python -m pytest -q` completed with
**725 passed and 21 subtests passed**. This verifies the software test suite,
not a live Webots session or physical robot.

### Live-call evidence

A real-time Webots run on 2026-11-26 recorded successful valid calls for 82 of
83 registered tools. A separate retest successfully exercised the remaining
`wait_for_object` case when its target was visible. Together, these provide
call coverage for the registered tools in those tested conditions; they do not
prove every argument, route, task, or end-to-end behavior works.

Some live results and audit logs referenced in the historical test record are
stored in Git-ignored local result directories. They may not be present in a
fresh clone. The [benchmark results](benchmarks/benchmark-results.md) retain
dated outcomes and their qualifications.

Run the live command harness only when Webots is ready and no other controller
owns the robot:

```powershell
.\START_STOP_ORBIT.ps1 -Mode livecommands
```

Review the generated JSON evidence. Distinguish successful calls from rejected
inputs, failures, timeouts, and skipped commands; an attempted call alone is
not a successful verification.

## Project layout

```text
START_STOP_ORBIT.ps1       Unified Windows launcher
orbit_mcp_server.py        MCP server entry point
orbit_chat.py              Local text-chat client
voice_chat.py              Local voice client
orbit_ros/
  nao/                     Live NAO session, MCP, house, memory and evidence
  metatool/                Planning, validation and execution
  pel/                     Tool registry, schema and safety components
  benchmark2d/             World2D benchmark and legacy research modules
tests/
  nao/ metatool/ pel/ benchmark2d/
tools/
  live/                    Live Webots harnesses
  legacy/                  Legacy research and benchmark entry points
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

## Limitations

- ORBIT is a Webots research prototype, not a production or safety-certified
  robot system.
- The house map is predefined; general-purpose visual recognition, SLAM, and
  physical NAO control are not provided by this project configuration.
- Navigation can be vetoed or fail. Successful runs in selected scenarios do
  not establish that all routes or starting poses work.
- Persistent memory is optional and advisory; it does not replace current
  observations or safety validation.
- Specialist coordination is limited and does not constitute autonomous
  multi-robot collaboration.
- Live evidence is scenario-specific. Software tests and tool-call coverage
  are not substitutes for exhaustive simulation or physical validation.

For detailed current implementation status and planned work, see
[implemented versus proposed features](docs/IMPLEMENTED_VS_PROPOSED.md).
