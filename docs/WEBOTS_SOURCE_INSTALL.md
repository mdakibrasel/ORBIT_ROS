# Installing the ORBIT Source in Webots

This guide installs the **ORBIT project**, not the Cyberbotics Webots engine
source tree.

## What the source package contains

- `webots/worlds/orbit_house.wbt` - the furnished NAO house world
- `webots/protos/` - two ORBIT custom PROTOs
- `webots/controllers/` - auxiliary Webots controllers
- `webots/motions/` - NAO motion files
- `orbit_ros/` - MCP, NAO, navigation, memory, safety and planning code
- `START_STOP_ORBIT.ps1` - Windows setup and launch automation
- `orbit_mcp_server.py` - MCP stdio entry point

## Prerequisites

- Windows 10 or later
- Webots R2025a
- Python 3.10 or later
- Git, if cloning instead of downloading a release
- VS Code, if using the included MCP Agent configuration

Do not download or compile `Webots_R2025a_source/`. That directory is a
separate upstream engine source checkout and is not required for this project.

## Install from GitHub

```powershell
git clone https://github.com/mdakibrasel/ORBIT_ROS.git
cd ORBIT_ROS
.\START_STOP_ORBIT.ps1 -Mode setup
```

If Git is not installed:

1. Open the [ORBIT ROS repository](https://github.com/mdakibrasel/ORBIT_ROS).
2. Select **Code**, then **Download ZIP**.
3. Extract the ZIP.
4. Open PowerShell in the extracted folder.
5. Run `.\START_STOP_ORBIT.ps1 -Mode setup`.

## Install Webots

Install [Webots R2025a](https://github.com/cyberbotics/webots/releases/tag/R2025a).
The project uses Webots standard-library object PROTOs and the standard NAO
PROTO, so an installed R2025a distribution is sufficient.

If Webots is in a non-default location, set:

```text
WEBOTS_HOME=C:\your\Webots\installation
```

in the repository's `.env` file.

## Open the project world

The supported launch sequence is:

```powershell
.\START_STOP_ORBIT.ps1 -Mode start
```

To open it manually:

1. Start Webots R2025a.
2. Open `webots\worlds\orbit_house.wbt`.
3. Press Play.
4. Wait for the `orbit_nao` external-controller listener.

Do not run another MCP or live robot owner while the Webots world is in use.
The controller port is `127.0.0.1:21235` by default (`orbit_ros/ports.py`). When Webots is started by hand, give it
`--port=21235`, or set `WEBOTS_CONTROLLER_URL` to the port it was started with.

## Connect MCP

Open the extracted/cloned folder in VS Code. Start `orbit-nao-webots` from
**MCP: List Servers**, or run:

```powershell
.\.venv\Scripts\python.exe .\orbit_mcp_server.py --robot nao --sim webots --keep-alive
```

Verify from VS Code Agent chat:

```text
Call connection_status
Call get_pose
```

## Update an existing installation

For a Git clone:

```powershell
git pull --ff-only
.\START_STOP_ORBIT.ps1 -Mode setup
```

Stop VS Code MCP and Webots before replacing the source folder. Re-run setup
after dependency or package changes.

For a downloaded ZIP, download a new release, extract it beside or over the
old folder, and review local `.env` settings. Do not copy `.venv`, generated
results, or private `.env` files into the source repository.
