# ORBIT ROS: Autonomous NAO Humanoid Robotics in Webots

[![Tests](https://github.com/mdakibrasel/ORBIT_ROS/actions/workflows/tests.yml/badge.svg?branch=main)](https://github.com/mdakibrasel/ORBIT_ROS/actions/workflows/tests.yml)
[![Version](https://img.shields.io/badge/version-1.0.2-blue)](https://github.com/mdakibrasel/ORBIT_ROS/releases/tag/v1.0.2)
[![DOI](https://zenodo.org/badge/DOI/10.5281/zenodo.25189549.svg)](https://doi.org/10.5281/zenodo.25189549)
[![Webots](https://img.shields.io/badge/Webots-R2027a-green)](https://cyberbotics.com/)
[![Python](https://img.shields.io/badge/Python-3.10%2B-blue)](https://python.org/)
[![Platform](https://img.shields.io/badge/Platform-Windows-lightgrey)](https://microsoft.com/windows)
[![License](https://img.shields.io/badge/License-MIT-yellow)](LICENSE)
[![Status](https://img.shields.io/badge/Status-Research%20Prototype-orange)]()
[![MCP](https://img.shields.io/badge/MCP-Enabled-purple)](https://modelcontextprotocol.io/)
[![NAO](https://img.shields.io/badge/Robot-NAO%20%28simulated%29-red)](https://www.aldebaran.com/en/nao)

> **ORBIT ROS** is a safety-gated humanoid robotics framework enabling **autonomous navigation, manipulation, and multi-task execution** for a **simulated NAO humanoid** in **Webots R2027a**, operated via **Model Context Protocol (MCP)** with LLM-powered planning.

**Keywords:** humanoid robotics, NAO robot, Webots simulation, autonomous navigation, robot manipulation, MCP tools, LLM planning, safety-gated robotics, Model Context Protocol

![3D overview of ORBIT ROS showing the living room, kitchen, bathroom and bedroom, with the NAO at its dock](screenshots/profile_gallery/11_full_house_clean.png)

*Live Webots 3D overview of the living room, kitchen, bathroom and bedroom, captured on 14 December 2026. The NAO is shown at its dock; this is a scene overview, not evidence of a completed task.*

### Evidence gallery

<table>
  <tr>
    <td align="center">
      <img src="screenshots/profile_gallery/02_live_dashboard.png" alt="ORBIT ROS live operations dashboard" width="420"><br>
      <strong>Live operations dashboard</strong>
    </td>
    <td align="center">
      <img src="screenshots/profile_gallery/03_transfer_results.png" alt="ORBIT ROS verified transfer results" width="420"><br>
      <strong>Verified transfer results</strong>
    </td>
  </tr>
  <tr>
    <td align="center">
      <img src="screenshots/profile_gallery/04_safety_obstacle_path.png" alt="ORBIT ROS obstacle and safety response" width="420"><br>
      <strong>Obstacle and safety response</strong>
    </td>
    <td align="center">
      <img src="screenshots/profile_gallery/05_living_room.png" alt="ORBIT ROS living-room scene" width="420"><br>
      <strong>Living-room scene</strong>
    </td>
  </tr>
  <tr>
    <td align="center">
      <img src="screenshots/profile_gallery/07_live_grasp.png" alt="Live ORBIT ROS box-grasp task" width="420"><br>
      <strong>Live box grasp</strong>
    </td>
    <td align="center">
      <img src="screenshots/profile_gallery/08_live_placed.png" alt="Live ORBIT ROS box placement" width="420"><br>
      <strong>Live box placement</strong>
    </td>
  </tr>
  <tr>
    <td align="center">
      <img src="screenshots/profile_gallery/06_cleaning_complete.png" alt="ORBIT ROS cleaning task completion" width="420"><br>
      <strong>Cleaning task completion</strong>
    </td>
    <td align="center">
      <img src="screenshots/profile_gallery/09_live_cleaning.png" alt="Live ORBIT ROS cleaning task" width="420"><br>
      <strong>Live cleaning task</strong>
    </td>
  </tr>
  <tr>
    <td align="center" colspan="2">
      <img src="screenshots/profile_gallery/12_house_plan_all_rooms.jpg" alt="Top-down plan of the whole ORBIT ROS house: kitchen, bathroom, living room and bedroom, with the NAO on its dock" width="900"><br>
      <strong>The whole house from above: kitchen, bathroom, living room and bedroom, NAO on its dock</strong><br>
      <sub>Stitched from 24 top-down Webots Supervisor captures (14 December 2026); unedited apart from resizing.</sub>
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

## What is new in v1.00 (December 2026)

The table below covers the Webots R2027a runs of 4-7 December 2026; the result folders are
listed in [docs/FIX_LOG_20261204.md](docs/FIX_LOG_20261204.md) and copied to
[evidence/](evidence/EVIDENCE_INDEX.md).

| Area | Verified result |
| --- | --- |
| Live sweep of all MCP tools | Latest sweep (6-7 Dec, two parts: `results_live/allcmds_20261206T035752Z` and `allcmds_resume_20261207T192526Z`): 103 of 103 commands called, 101 with a successful valid call; 104 of 107 valid calls succeeded; all 25 invalid-argument calls handled correctly; 6 of 7 state checks passed. Failures: `return_chocolate_box` missed the grasp after a successful transfer (box left upright on table 3), `recover_missing_boxes` then did not recover it, and `stand_up` from the back (known limitation). The earlier single-run sweep of 5 Dec (`allcmds_20261205T162126Z`): 102 of 103 with a successful valid call. |
| Box transfers between the four numbered tables | Matrix of 5 Dec: 8 of 8 transfers and returns succeeded, placement error 0.1-7.5 mm. Later runs had one settle failure and two untraced failures (#50, #51). |
| Room and whole-house cleaning | Measured live coverage of the reachable floor 95.5-97.9 % per room. |
| Charging station | Battery, automatic walk home and charging in one live cycle; dock lights follow the real dock state (idle, charging, full, error, task received, returning), with an animated three-ring display (fix log #52). |
| Dock operations dashboard | The station monitor (original 0.40 x 0.25 m, 512 x 320 px) shows only real state: battery and charging, dock link, the MCP server's tools, the running command with arguments and measured progress, the tool's returned result and message, and the latest full test run with the tests naming the tool. Faults appear only when measured. Live: 15 of 15 checks on 7 Dec (charging, executing, completed, rejected, standby, killed session -> "dock service not responding", recovery, "session closed"; fix log #74, #75). |
| Display camera | Robot in view in 100 % of frames over six live tasks (5 Dec). After the framing fix of 6 Dec the tracked robot is centred left of the device overlays: 1952 of 1952 live samples inside in two runs (a first run: 94.5 %, not traced; fix log #61). |
| Free camera and zoom | `camera {mode: "free"}` leaves the view to the Webots mouse controls (right drag pan, left drag rotate, wheel zoom); live: ORBIT moved the view 0.0 m over 20 s with a command and a scene reload in between, and real mouse messages moved it. Zoom in/out, cursor-centred zoom and limits: 19 of 19 live checks (fix log #56-58, #62). |
| Several API keys | `GROQ_API_KEY`, `_2` ... `_9` with automatic failover and per-key quota records; live: 3 keys READY, a rejected key failed over to the next (fix log #63). |
| Safety | No-go zones never entered, stop latch held, invalid arguments rejected before any motion. |
| Tests | Full `pytest` suite: 597 passed, 0 failed, 0 skipped (7 Dec 2026, `logs/tests_20261207T221850Z_10432.json`). |

### Results of 8-14 December 2026

These runs used a later working copy than the released code (1.0.2). Some of its changes, such
as the `survey_boxes` tool and the firmer closing of the fingers in the grasp test,
are not in the released code yet, so the release may not reproduce every result
below. The linked folders hold the recorded summaries; images, trajectories and
model weights are not included.

| Area | Result |
| --- | --- |
| Detour around an unmapped box (open floor) | 3 of 3 live trials reached the goal ([record](results_experiments/detour_open_floor_20261208T023142Z/summary.json)). In and just behind the kitchen doorway, on 5 December, the robot stopped and refused instead. |
| Box transfers over all 16 table routes | Three live runs verified 12, 1 and 6 of 16 routes by camera and simulator position. **No run completed all 16.** No falls. Records: [run 1](results_experiments/box_routes_20261208T071818Z/summary.json), [run 2](results_experiments/box_routes_20261208T131553Z/summary.json), [run 3](results_experiments/box_routes_20261208T161410Z/summary.json). |
| Box colours and tables by camera | The opening surveys of those runs identified 23, 24 and 23 of 24 boxes. |
| Whole-house cleaning | 98.7 % of the reachable floor in one run of 7.6 hours: living room 99.3 %, kitchen 99.7 %, bedroom 96.0 %, bathroom 98.2 % ([record](results_experiments/coverage_after119_live_webots_20261209T172917Z/results.json)). The run of 5 December reached 95.6 %. |
| Grasp test | 9 of 9 with the firmer finger closing, 0 of 9 without it, in two runs ([6 + 6](results_experiments/grasp_ab_20261208T015154Z/summary.json), [3 + 3](results_experiments/grasp_ab_20261208T032926Z/summary.json)). An earlier run was [invalid](results_experiments/grasp_ab_20261208T013739Z/INVALID_RUN_NOTE.md) because the hand already held a box. In a separate routine test it passed 3 of 4. |
| Box left in the hand after a crash | One live run: the next session carried the box back to its table, 7 of 7 checks ([record](results_experiments/held_box_recovery_20261208T202009Z/summary.json)). |
| Voice input | One live run with two recorded English phrases, from speech to robot action and spoken answer ([record](results_experiments/voice_e2e_20261208T041933Z/summary.json), [correction note](results_experiments/voice_e2e_20261208T041933Z/CORRECTION_NOTE.md)). |
| YOLO furniture recognition | The robot reached 8 of 8 items, but the standard YOLOv8n model named only 2 of 8 ([record](results_experiments/yolo_live_20261208T033715Z/summary.json)). |
| Detector trained on the simulated house | mAP50 0.803 and mAP50-95 0.614 on 87 held-out simulated images, 33 classes scored ([record](results_experiments/vision_eval_best_test_20261214T125118Z.json)). The training was interrupted after 19 of 80 epochs. An earlier figure of 0.795 belonged to weights saved during that training and since overwritten. Live on the robot (14 December, one run in the same house as the training images): 26 of the 34 items in view recognised, of 39 checked ([record](results_experiments/vision_live_20261214T133006Z/summary.json)). |
| Planning in 13 languages | 65 of 65 correct plans for five instructions per language with Groq, offline and without the robot ([record](results_experiments/multilingual_20261209T132329Z/summary.json)). Gemini was unavailable for all 65. |
| Live commands in four languages (14 December) | 4 of 4, one each in Hungarian, Chinese, French and Turkish, checked by the simulator position ([record](results_experiments/multilingual_live_20261214T131745Z/summary.json)). |

### Does planning first pay off?

Six tasks, three repetitions each, live on 5-6 December 2026 with
`openai/gpt-oss-120b` on Groq ([trial data](https://github.com/mdakibrasel/ORBIT_ROS/tree/main/evidence/09_language_and_llm)):

| Mode | Success | Model calls per task | Tokens per task | Cost per task |
| --- | --- | --- | --- | --- |
| Stepwise tool calling | 17 of 18 | 2.8 | 6,922 | $0.0024 |
| Automatic routing with plan-and-execute | 18 of 18 | 3.7 | 10,497 | $0.0038 |

The means use the 17 task pairs with token data in both modes. One stepwise trial
ended with a provider error and recorded no tokens; an earlier version of this table
counted it as zero, which made the difference look larger (62 %).

Planning used about 52 % more tokens, and one extra success in 18 trials is too
few to show that it is more reliable.

What is **not** shown: getting up from lying on the back (40 live attempts, none
worked), picking a box up from the floor, a complete run over all 16 table routes,
a task completed through live plan repair (ten live attempts, none completed it), a physical NAO,
and ROS 2 at run time for the NAO. See
[Limitations](#limitations).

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
- Webots R2027a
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

1. Install [Webots R2027a](https://github.com/cyberbotics/webots/releases/tag/R2027a)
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

The ORBIT house's floor, wall, and custom-furniture texture maps are bundled
under `webots\protos\textures` and resolved relative to `orbit_house.wbt`.
They use Webots' highest image-texture filtering and restrained normal-map
strength. Standard furniture and NAO PROTOs use pinned Webots R2027a URLs to
avoid legacy asset fallback warnings. The included maps retain the Webots
Apache-2.0 license in that folder.

The standard Webots installation already supplies the NAO PROTO and the
furnished-object PROTOs referenced by `orbit_house.wbt`. No separate
`Webots_R2025a_source` checkout is required.

### Install and launch

1. Install Python and Webots. The [Webots R2027a release](https://github.com/cyberbotics/webots/releases/tag/R2027a)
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

Typed and spoken input share one conversation pipeline,
`orbit_ros/nao/conversation.py`. They use the same history, model and MCP
tools, and the same safety guard. In voice mode you can speak (press Enter on
an empty line, speak, press Enter) or type at the same prompt.

- **Any language, natural phrasing.** The language model reads the request in
  context, including informal speech, misspellings and mixed-language
  sentences, and identifies the language itself. For speech, Whisper's
  detected language is passed along as a hint.
- **Speech recognition check.** Whisper can mistake closely related languages
  for each other: live, a Bengali sentence was transcribed as Hindi. When
  Whisper detects a language outside `ORBIT_VOICE_LANGUAGES` (default
  `en,bn,tr,hu` in `.env`), the audio is transcribed again with each listed
  language, and the most confident transcript wins.
- **Answers in the user's language,** printed and spoken. An installed Windows
  voice is used when one exists for that language. Otherwise cloud speech is
  used: Gemini TTS with `GEMINI_API_KEY`, or OpenAI with `OPENAI_API_KEY`. A
  default Windows install has only English voices.
- **Talking is separate from acting.** Questions get spoken answers with no
  robot motion. Ambiguous requests get one clarifying question. The robot
  reports only what tool results confirm, and says when it does not know.
- **Follow-ups** such as "again", "the other one" or "now table 4" are
  resolved from the conversation history (the last 20 turns).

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
Clean the whole house thoroughly.
Visit tables 1, 3, 1, 4, 1, 2, then 1.
Move the red box from table 1 to table 3.
Put the red box back where it was.
Where are the chocolate boxes?
Dance.
Perform tai chi.
Sit down.
Lie down.
Stand up.
Return safely to home.
```

For direct MCP tool calls, send one at a time:

```text
Call go_to_room with room=kitchen
Call turn with direction=left and degrees=60
Call clean_room with room=kitchen, pattern=quick, and mode=vacuum
Call clean_house with pattern=full
Call visit_tables with route=[1, 3, 1, 4, 1, 2, 1]
Call transfer_chocolate_box with colour=red, from_table=1, to_table=3, experimental=true
Call return_chocolate_box with colour=red, experimental=true
Call recover_missing_boxes with table=1, experimental=true
Call object_locations
Call dance
Call tai_chi
Call sit_down
Call lie_down with experimental=true
Call stand_up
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
the system does not provide SLAM.
`describe_view` and `search_visible_object` use map-based visibility, not
camera-image recognition.

For optional image-based detection, install the local YOLO dependencies and
download the pretrained model once:

```powershell
.\.venv\Scripts\python.exe -m pip install -r requirements-vision.txt
New-Item -ItemType Directory -Force results_mcp | Out-Null
Push-Location results_mcp
try { ..\.venv\Scripts\python.exe -c "from ultralytics import YOLO; YOLO('yolov8n.pt')" }
finally { Pop-Location }
```

Restart the MCP server and call `detect_objects`. It analyzes the NAO top
camera locally on CPU, returning COCO class labels, confidence, and pixel
bounding boxes. It does not infer distances, update the map, or control
motion. An empty result means no detections passed the model threshold, not
proof that the scene contains no objects. The pretrained model can also
misidentify simulated objects, or miss small, obscured, or unsupported ones.
Ultralytics is offered
under AGPL-3.0 or a commercial license; review its terms before use or
distribution. The model file is stored in the Git-ignored `results_mcp`
directory and must be downloaded again if it is removed.

`camera` changes the Webots display viewpoint; `look` uses the NAO's separate
top camera. A wall close to the robot can fill the `look` image.

**Display camera modes.** `follow` (started by `load_scene`) tracks the robot
from inside its room and keeps it centred in the part of the 3D view that the
Webots device overlays (camera, TV and station screens on the right) do not
cover. `overview` shows the whole house, `closeup`, `target` and `human` frame
one subject, `reset` restores the world's saved view.

**Free camera.** `camera` with `mode: "free"` (chat: `/view free`) stops ORBIT
from moving the view at all, also across `load_scene`, until another mode is
chosen. The whole house can then be navigated with the standard Webots mouse
controls: left drag rotates the view around the object clicked (around the
camera itself on the background), right drag pans the scene horizontally and
vertically, and the wheel (or a vertical drag with the middle button) zooms.
Selecting objects and Shift + drag to move them work as usual, and the robot
and simulation keep running. While `follow` is
active, a mouse move is also respected: tracking waits until the mouse has been
idle for `ORBIT_VIEW_USER_HOLD_S` seconds (default 6) and then glides back,
keeping the user's zoom.

**Zoom by command.** `camera` with `zoom: "in" | "out" | <factor>` dollies the
view; with `at: [x, y]` or `[x, y, z]` it zooms toward that point and keeps it at
the same place on screen, without turning the
view. Distances are limited to 0.6 m from the point and 40 m.

### Command intent and cleaning

The MCP instructions guide the language-model client to choose `clean_house`
for a house-cleaning request, `patrol_rooms` for patrol, and `detect_objects`
for image-based object identification. Language-model tool selection is not
guaranteed; check its proposed actions and results. If several objects are
detected, specify which one you mean. Object labels are predictions, not
confirmed identities. Use the default stepwise chat mode for an answer based
on the detector output; voice chat reads the answer aloud through the host.

The simulated vacuum or mop head is hidden when no cleaning action is active,
including during patrol and after cleaning. The selected mode persists for
later cleaning; floor coverage remains an estimate, not actual dirt sensing.
Reload the generated Webots world and restart the MCP server to load this
change; reloading the world resets the simulation.

### Experimental joint motion

The Webots-only `get_joint_positions` reads the 38 simulated hand, arm and leg
devices and their limits. `move_joints` takes a `targets` object of joint names
to radians, `duration_s` (1 to 10), and `experimental: true`. It interpolates
from measured positions using a minimum-jerk curve, rejects changes over
0.35 radians per joint, and checks motor limits, velocity and mapped clearance.
For example: `{"targets":{"LPhalanx1":0.1},"duration_s":2,"experimental":true}`.
Query current positions first; targets must be within 0.35 radians of them.
These are simulated device names, not 38 independent physical NAO degrees of freedom.

`smooth_motion` takes an existing motion name such as `wave` or `forward` and
`experimental: true`. It interpolates the shipped keyframes without the
Supervisor teleport fallback. For `wave`, consecutive linear keyframe samples
are combined so the arm does not decelerate at every sample; turns and holds
are retained. Other motions retain their original keyframes. Both tools stop on a detected fall or
cancellation and check final joint feedback, but do not guarantee balance,
self-collision avoidance, or clearance from unmapped objects. Smooth walking
may fail or fall and has not been live-calibrated. Existing walking and
`wave` remain unchanged. The fake backend cannot validate joint motion.
On 2026-12-02, a live Webots test completed a small left-shoulder trajectory
and return, and `smooth_motion` completed a wave with NAO upright. This does
not validate other gestures or walking. Webcam mirroring and inverse-kinematics
reaching are not implemented.

For a simpler right-arm reach-like gesture, leave the legs stationary and use
the existing controller rather than starting another Webots controller. First
check `get_joint_positions` and ensure the robot is upright with clear space
around its arm and hand. The following example was tested from approximately
`RShoulderPitch=1.4`, `RElbowRoll=0`, and all right phalanges at `0` radians:

1. Call `move_joints` with:
   ```json
   {"targets":{"RShoulderPitch":1.15,"RElbowRoll":0.1,"RPhalanx1":0.2,"RPhalanx2":0.2,"RPhalanx3":0.2,"RPhalanx4":0.2,"RPhalanx5":0.2,"RPhalanx6":0.2,"RPhalanx7":0.2,"RPhalanx8":0.2},"duration_s":2,"experimental":true}
   ```
2. Only if the first call succeeds and the robot remains upright, return using:
   ```json
   {"targets":{"RShoulderPitch":1.4,"RElbowRoll":0,"RPhalanx1":0,"RPhalanx2":0,"RPhalanx3":0,"RPhalanx4":0,"RPhalanx5":0,"RPhalanx6":0,"RPhalanx7":0,"RPhalanx8":0},"duration_s":2,"experimental":true}
   ```

These are absolute targets, not a general preset: each target must be within
0.35 radians of its measured starting position and within its motor limits.
The existing clearance guard still applies. Both calls completed in a live
living-room test and the robot remained upright. This small gesture does not
aim at an object or verify contact, grasping, or carrying.

`test_grasp` is an experimental Webots-only physics test, invoked with
`{"experimental":true}` in an open area, starting with the right shoulder
near 1.4 radians (accepted range: 1.2 to 1.6). It moves the right arm, opens
the hand, creates a temporary lightweight spherical prop on a small stand near
the hand, closes the fingers, and attempts a small lift. Success requires matching contacts on both a finger
and thumb and at least 0.015 m of lift sustained for 0.5 seconds. The prop is
removed after the test; no attachment or object teleport is used for the lift.
The test may fail due to the wrist pose, balance, contact or prop placement, and
the arm and hand may be left in their last positions. It is not a household
object grasping or carrying implementation. The mapped-clearance, stop and fall
checks remain active, but arm collisions are not guaranteed safe. On 2026-12-02
a live Webots test lifted the prop at least 0.054 m while maintaining contacts
at `RPhalanx1`, `RPhalanx4` and `RPhalanx8` for 0.5 seconds. The prop and stand
were then removed. This verifies the staged test only, not reaching, grasping
or carrying existing household objects.

The generated house now gives the TV remote a collision body and 0.06 kg of
mass. Reload the Webots world to apply this change. Its map location is the
initial position only; it may move under physics. This change alone does not
enable NAO to navigate to, reach, or grasp the remote.

`reach_point` is an experimental Webots-only right-arm reach to world
coordinates in metres, for example
`{"x":4.65,"y":3.21,"z":0.26,"experimental":true}`. It checks the arm
model against the live wrist position before moving, requires 0.6 m clearance
from mapped obstacles and no-go zones, and checks the measured hand position
afterward. In an isolated Webots world, the model matched four measured arm
poses within 0.00002 m, and one empty-space reach ended 0.0037 m from its
target. This does not verify a reach in the house. Reaching does not identify
or grasp an object, and the trajectory does not guarantee balance,
self-collision avoidance, or clearance from unmapped objects. In an isolated
remote pickup trial, the arm knocked the remote off its support; pickup failed.
For a reach near the TV remote, pass `"protect_object":"TV remote"` to stop
on the first detected robot contact or more than 0.005 m of remote root movement.
This precaution does not close the fingers or perform a pickup.

The standalone TV-side candy-box stand and box (generated Webots solids 40 and
41) have been removed from the default house. The 24 coloured chocolate boxes
on the four numbered tables remain; the old `pick_up_candy_box` tool was removed on
2026-12-04 because its props no longer exist. `transfer_chocolate_box` is the experimental
Webots-only simulation tool for an explicitly requested colour/table transfer;
it requires explicit consent, uses guarded table approaches, and refuses
unreachable or obstructed manipulation poses. Live Webots verification is
still required before treating a transfer as reliable.

### Numbered chocolate tables

The generated house has four numbered tables, one per room: table 1 in the
living room, table 2 in the bathroom, table 3 in the kitchen and table 4 in the
bedroom. Each table stands flush against a wall (back edge on the wall face, no
gap) with its front to the room. Their narrow 0.85 m by 0.16 m tops hold one row
of six boxes plus two free slots for transfers, and each has a number badge.
The guarded planner checks approaches to every box slot and routes between
every table.

The chocolate boxes are 2.5 cm by 2.5 cm by 3 cm: the NAO hand closes around
only about 2-3 cm between thumb and curled fingers, so larger boxes could not be
gripped. Colours, mass and count are unchanged.

`go_to_table` walks to a point in front of a table and faces it.
`choose_box_colour` segments box colours in the NAO top-camera image (640 x 480)
and associates the detection with a visible numbered table. The colour
detector also accepts other colour names (pink, cyan, brown, white, grey, black,
magenta, ...) and `#rrggbb` values.

`transfer_chocolate_box` (experimental, Webots only, `experimental=true`) moves a
box between any two tables by walking; the robot is never teleported:

1. Walk to a pre-position in front of the source table, face it squarely,
   confirm the box with the camera, raise the right arm forward.
2. Settle: full and shortened walking steps (about 4 cm, the recorded gait
   with a scaled stride) planned onto the narrow band of box positions the hand
   reaches, re-measured after every step.
3. Grasp: sideways pinch (palm facing the box), hand lowered straight down
   beside the box, fingers closed until they touch it from both sides. Then a
   Webots `Connector` in the hand locks onto the box. The NAO hand has one motor
   for all fingers and cannot hold a small solid object by friction alone
   (form closure is needed, see Müller et al., "Grab a Mug", Humanoids 2012), so
   the lock stands in for a firm grip; it engages only after real two-sided finger
   contact and never pulls the box (`snap FALSE`).
4. Lift, step back, walk to the destination table, settle in the same way,
   lower the box onto a free slot, unlock, open the fingers and lift the hand.
   Placement is verified (on the tabletop, supported, released).

The destination slot is chosen from the boxes measured on that table at that
moment: a slot is offered only if the box fits with 1 cm to every neighbour and
clear of the number badge, and the reachable slot with the shortest walk wins.

Box locations are remembered. The robot memory (SQLite, `objects` table: one
row per box, no duplicates) keeps each box's original position (where it was
first seen, never overwritten), its position before the latest pickup and its
last measured position. The record changes only after the simulator confirms
the pickup (grip, lift and lock) or the placement (re-measured position). A
moved box stays where it was put, and the source slot stays empty: nothing
moves boxes back or refills slots. `return_chocolate_box` (experimental,
`experimental=true`) runs only when asked. It carries the box back to its exact
original position and refuses if another object occupies it.
`object_locations` lists measured against remembered positions and each
table's free slots. Memory also keeps each box's destination table.
`recover_missing_boxes` (experimental) checks one table. A box counts as missing
only when its measured position and the robot's own camera picture of the table
agree. The box is then fetched from the table it really stands on and put back
on its original position, or on the nearest free slot if that is occupied.
Nothing else moves, and memory changes only after the placement is measured. With memory off (`--no-memory`) the records last for the
session only.

Walking to and from tables uses the A* route with its corners only (straight
legs). The robot turns only when walking on would miss the next waypoint by
more than its arrival radius, so walking drift does not cause zigzag
corrections. When a full step's reach would come too close to furniture on the
final approach, a short step is used instead.

Contact with the table, other boxes or any non-finger robot part stops the
transfer with a message. Install `requirements-vision.txt` for the Pillow/NumPy
image processing; no YOLO weights are needed. Reload the Webots world after
regenerating it with `python tools/make_house_world.py`.

House lighting: each room has a warm-white `CeilingLight` (intensity 6-7)
whose light casts shadows. The lamp model itself does not: the Webots
`CeilingLight` puts its point light inside its own 15 cm bulb sphere, and
letting the fixture cast shadows made one broken shadow per room. Six
shadowless warm fill lights (radius beyond the house diagonal, so no light-edge
arcs) light corners evenly. Measured in the Webots render: mean brightness
0.56-0.69 in every room, at most 2.8% near-black pixels and 0.5% overexposed
pixels.

House and room cleaning measure coverage and add offset sweep rows in rooms
that fall below the selected pattern's coverage target. Cleaning uses
boustrophedon rows (alternating direction, split around furniture). The
`full` pattern then adds a gap-fill pass: the robot repeatedly visits the
nearest uncleaned floor cell (wall edges, corners, spaces beside furniture),
faces it and brushes it, until the room is covered or every remaining cell has
been tried once. `full` requires 90% of each room's reachable floor (96-99% in
the offline simulator); `quick` stays a fast partial pass (34%). Object
fetching and transfers use direct point-to-point routes, never the sweep.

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

Use `scripts/check_env.py` to check configuration without printing key values. To list
available models or check provider access, use `tools/llm_check.py`:

```powershell
.\.venv\Scripts\python.exe scripts/check_env.py
.\.venv\Scripts\python.exe tools/llm_check.py --provider groq --list-models
.\.venv\Scripts\python.exe tools/llm_check.py --provider groq
```

Replace `groq` with `gemini`, `cerebras`, `openrouter`, or `openai` as
appropriate. The check sends one short request and prints its latency, token
usage and the quota the provider reports; it does not verify robot control.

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

The current registry exposes 103 uniquely named tools: 59 robot tools and 44
session/planning/diagnostic/research/evidence tools. The server generates
robot tool schemas from the runtime registry; the active client's MCP tool list
is the authoritative inventory.

Tool categories include:

- **Navigation and motion:** `go_to_room`, `go_to_object`, `walk_forward`,
  `turn`, `return_to_start`, `safe_patrol`
- **Perception and state:** `look`, `detect_objects`, `describe_view`, `get_pose`, `get_map`,
  `get_robot_health`
- **LEDs:** `set_led` controls the chest, eyes, ears, and feet. RGB LEDs use an
  integer `0xRRGGBB` value; ears use blue brightness from 0 to 255. A successful
  call confirms the command was sent, not that its appearance was verified.
  Status lights follow command execution automatically: idle, finished, failed
  or interrupted -> eyes solid red, ears back to their idle value; while a command
  runs -> eyes solid green and the ear lights animate (a chasing brightness
  pulse on the NAO's blue ear LEDs, or a colour cycle on LEDs that support it).
  For a bright red left eye, use
  `{"device":"Face/Led/Left","value":16711680}`; use `0` to switch it off.
  In a live house test, the user confirmed that this left-eye command was visible.
- **Whole-body motion:** `dance`, `tai_chi`, `sit_down`, `lie_down`,
  `stand_up` (real get-up motions, no teleport)
- **Tables and objects:** `go_to_table`, `visit_tables`, `choose_box_colour`,
  `transfer_chocolate_box`, `return_chocolate_box`, `object_locations`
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

**Local verification on 2026-12-07:** `python -m pytest -m "not live" -q` ran
597 tests: 597 passed, 0 failed, 0 skipped (report
`logs/tests_20261207T221850Z_10432.json`, after the last code change). The same
597 also passed on 2026-12-06 (`logs/tests_20261206T081016Z_25000.json` and
`logs/tests_20261206T084236Z_26408.json`). No test currently carries the `live`
marker, so both commands select the same tests; live behaviour is checked by the
scripts in `tools/live/`. The suite is smaller than before because the TurtleBot
and 2D-benchmark code and their tests were removed (fix log #60). This verifies the
software, not a live Webots session or a physical robot. (Earlier records:
2026-12-05, 894 tests before the removal; 2026-11-28, 725 passed and 21 subtests.)

### Live-call evidence

A real-time Webots run on 2026-11-26 recorded successful valid calls for 82 of
83 registered tools. A separate retest successfully exercised the remaining
`wait_for_object` case when its target was visible. Together, these provide
call coverage for the tools registered at that time; they do not prove every
argument, route, task, or end-to-end behavior works.

On 2026-12-02, a restarted live Webots MCP server accepted `set_led` commands
for all seven LED devices. This confirms command delivery, not the appearance
of each LED. A live `detect_objects` call returned two tentative labels from
the top camera; neither label was independently verified. These checks did not
establish reliable recognition. (Box transfers were added later, in December:
the NAO lifts a box with a pinch grip held by a Webots connector lock; see
[What is new in v1.00](#what-is-new-in-v100-december-2026).)

For example, the original `benchmark_compare` call used an empty input, and
`follow_object` reached an already-near fridge without moving. The original
agent-coordination test was advisory only. These calls do not establish that
nonempty comparisons, moving approaches, or multi-agent execution all work.
`follow_object` approaches mapped, stationary objects; it does not track
moving objects or people. The optional image detector supports the generic
`person` class, but physical-person detection has not been validated. NAOqi
hardware APIs and a physical NAO controller are not implemented; see the
[official NAOqi API reference](https://doc.aldebaran.com/2-8/naoqi/index.html)
for the separate physical-robot platform.

On 2026-12-02, a live MCP call compared two existing Webots benchmark
directories and returned two runs. Explicit summary-file paths initially
returned zero runs; the code now accepts both files and directories, with
regression tests. The restarted server has not yet been live-tested with
explicit summary-file paths.

On 2026-12-02, a real-time Webots retest reached the sofa from the
living-room start, then reached the bedroom from the sofa; NAO remained
upright. This checks one route following an earlier bedroom-navigation
failure, not every possible starting pose or route. The local audit log is
`results_mcp/nao_session_20261202T053716Z_17168.jsonl`.
In a separate single-step live check in the bedroom, the pose changed by
0.093 m and the reported fallback counter remained at zero. The updated
full-command harness was not run for that check.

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
The `walk_forward` verification records pose displacement and the change in
Supervisor fallback count separately. A fallback, missing counter, or lack of
progress is not evidence of movement without a fallback; a safety veto is
reported as guarded, not as movement. This check covers one walk, not every
motion in the run.

## Project layout

```text
START_STOP_ORBIT.ps1       One-click Windows launcher (start / stop, chat, voice, live checks)
orbit_mcp_server.py        MCP server entry point (Claude Desktop, VS Code and other MCP clients)
orbit_chat.py              Text-chat client
orbit_webots.py            Start, stop and check the Webots simulator
scripts/                   Other clients and utilities: voice chat, dashboard, Gemini/Groq clients, check_env
orbit_ros/
  nao/                     Live NAO session, MCP tools, house, memory and evidence
  metatool/                Planning, validation and execution
  dashboard/               Live monitoring web page
tests/                     Offline test suite (pytest -m "not live") and live tests
tools/
  live/                    Live Webots experiment harnesses and the run queue
  vision/                  Detector dataset, training and evaluation
webots/                    Worlds, prototypes and controllers
configs/ manifests/        Configuration, pricing and experiment manifests
results/                   Summary results and figures
results_experiments/       Dated live-experiment records (logs, JSON, key images)
evidence/                  Curated evidence index and trial logs
screenshots/ metadata/     Central image folder and capture sidecars
benchmarks/                Benchmark summaries
docs/                      Guides and reference pages; docs/archive/ holds dated phase and audit reports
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
- Known open issues (fix log): getting up from lying on the back fails (#20);
  two transfer failures are not yet traced (#50 camera did not confirm the
  placed box, #51 a commanded turn did not turn); the settle retry (#49) and the
  provider-400 resample (#47) are verified offline only.
- Box transfers are not reliable over long sequences: the three 16-route runs of
  8 December verified 12, 1 and 6 routes. A box that falls on the floor cannot be
  picked up by the robot.
- An unmapped obstacle is passed only where there is room; in a doorway the robot
  stops and refuses.
- The standard YOLO model recognises little of the simulated furniture (2 of 8).
  The detector trained for this house named 26 of 34 items in view in one live
  run (14 December), but its training images come from the same house.
- No task has been completed through plan repair. In ten live attempts a repaired
  plan ran three times. In the last one (15 December) the robot brought the moved
  box back to its home slot but turned 37 degrees (limit 20), and the next repair
  moved table 2's own red box instead: a colour and a table do not identify one
  box. Observation-driven replanning is shown in offline tests only.
- Most live experiments have few trials, and the same person wrote and tested the
  system. The robot's pose comes from the simulator, and a simulated connector
  completes the grip after finger contact, so the tasks are easier than on a real
  robot.
- ROS 2 is not used at run time for the NAO; the robot runs in Webots only.
- Live evidence is scenario-specific. Software tests and tool-call coverage
  are not substitutes for exhaustive simulation or physical validation.

For detailed current implementation status and planned work, see
[implemented versus proposed features](docs/IMPLEMENTED_VS_PROPOSED.md).

## Citation

If you use ORBIT ROS, please cite it:

```bibtex
@software{rasel_orbit_ros_2026,
  author    = {Rasel, Md Akib},
  title     = {{ORBIT ROS: Safety-Gated Humanoid Robotics in Webots}},
  year      = {2026},
  version   = {1.0.2},
  publisher = {Zenodo},
  doi       = {10.5281/zenodo.25189549},
  url       = {https://doi.org/10.5281/zenodo.25189549}
}
```

This DOI always leads to the newest version. Version 1.0.2 itself is
[10.5281/zenodo.25189550](https://doi.org/10.5281/zenodo.25189550).

## Licence

ORBIT's own code and documentation are released under the [MIT Licence](LICENSE).
Third-party material keeps its own terms:

- Texture maps in `webots/protos/textures` come from Webots and stay under
  [Apache-2.0](webots/protos/textures/LICENSE).
- The motion files in `webots/motions` are unmodified copies from Webots, which is
  licensed under Apache-2.0.
- Some controllers in `webots/controllers` are adapted from Webots; their source
  files carry the original notices.
- The optional object detector uses Ultralytics, offered under AGPL-3.0 or a
  commercial licence. It is not needed for the core system.
