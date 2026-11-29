"""Model Context Protocol (MCP) server for ORBIT ROS (v0.15), standard library only.

    python orbit_mcp_server.py --sim world2d        # started by the AI client (Claude Desktop, VS Code, Gemini CLI, ...)

Transport: stdio, newline-delimited JSON-RPC 2.0, as the MCP specification defines it. Implemented: initialize (protocol versions
2024-11-05 to 2025-11-25), notifications/initialized, ping, tools/list, tools/call. This is the "tools" part of MCP, which is all an AI
client needs to drive the robot. Written without the `mcp` package on purpose: ORBIT keeps running on the standard library + numpy, and
nothing extra has to be installed for the AI client to start the server. tests/test_mcp_server.py checks it against the official MCP
Python SDK client when that package is installed.

The robot tools are generated from the PEL tool registry (orbit_ros/pel/registry.py), and every one of them is executed by
OrbitMcpSession.robot_call, i.e. through the registry and the safety guard (see orbit_ros/nao/mcp_bridge.py). The JSON schemas below only help
the AI client form a call; the registry is the authority and re-checks every argument.
"""
from __future__ import annotations
import json, sys, threading, time, traceback, uuid
from orbit_ros.pel.registry import REGISTRY
from orbit_ros.nao.mcp_bridge import OrbitMcpSession, scene_list
from . import house

SERVER_NAME = "orbit-ros"
PROTOCOL_VERSIONS = ("2025-11-25", "2025-06-18", "2025-03-26", "2024-11-05")     # newest first

INSTRUCTIONS = """You control ORBIT, a TurtleBot3 robot in a simulated room (World2D, or Webots when the server was started with --sim webots).
Map: grid of 1 m cells, x to the right, y up. yaw 0 = facing +x, 90 = +y, 180 = -x, 270 = -y. Turning LEFT adds 90 degrees, RIGHT subtracts.
move_forward moves along the current heading. Objects occupy one cell; the robot cannot enter them or leave the room.
Typical loop for a request in natural language: get_pose and describe_view (objects come with an estimated world cell), decide, then use
move_forward / turn, or goto_cell for a target cell; check the result and observe again. Use set_no_go_cells when the person says to keep
away from somewhere. Every robot call is checked by the ORBIT tool registry and safety guard: a call that is "rejected" (invalid) or
"vetoed" (unsafe) did NOT move the robot; read the message and choose another action. stop_robot halts the robot; only load_scene restarts it.
"""

ROBOT_DOC = {
    "move_forward": "Drive straight ahead along the current heading by a whole number of 1 m cells (0..12).",
    "turn": "Turn on the spot. LEFT = counter-clockwise (+90 deg per quarter turn), RIGHT = clockwise.",
    "clean": "Clean the cell the robot is standing on.",
    "describe_view": "Camera: objects in view with label, image_x (-1 left edge .. +1 right edge), apparent_size, bearing_deg (left positive), "
                     "distance_m and the estimated world cell world_xy.",
    "get_pose": "The robot's reported pose: x, y (cell), yaw_deg (0/90/180/270), room_w, room_h.",
    "localize": "Map-based localiser: corrects the pose estimate after odometry drift.",
    "report": "State an answer to a question the person asked (for example how many boxes are in the room).",
    "stop_robot": "Emergency stop. The robot refuses every motion afterwards until load_scene.",
    "goto_cell": "Drive to map cell (x, y) on a shortest path through cells not believed blocked (many robot actions, each one checked).",
    "cover_region": "Clean every reachable cell of one half of the room (halves relative to the heading at the start of the scene); "
                    "avoid = cells never to enter.",
}

def _arg_schema(a) -> dict:
    d = {"description": a.doc} if a.doc else {}
    if a.kind == "int":
        d.update(type="integer"); d.update({k: v for k, v in (("minimum", a.min), ("maximum", a.max)) if v is not None})
    elif a.kind == "enum":
        kind = "boolean" if all(isinstance(v, bool) for v in a.values) else "integer" if all(isinstance(v, int) for v in a.values) else "string"
        d.update(enum=list(a.values), type=kind)
    elif a.kind == "intlike":
        d.update(type="integer")
    elif a.kind == "cells":
        d.update(type="array", items={"type": "array", "items": {"type": "integer"}, "minItems": 2, "maxItems": 2})
    else:
        d.update(type="string")
    return d

def robot_tool_def(name: str) -> dict:
    s = REGISTRY[name]
    schema = {"type": "object", "properties": {k: _arg_schema(a) for k, a in s.args.items()},
              "required": [k for k, a in s.args.items() if a.required]}
    ann = {"title": name.replace("_", " "), "readOnlyHint": s.category == "sensing", "destructiveHint": False,
           "idempotentHint": bool(s.retry_safe), "openWorldHint": False}
    return {"name": name, "description": ROBOT_DOC.get(name, name) + " Checked by the ORBIT registry and safety guard before it is sent.",
            "inputSchema": schema, "annotations": ann}

_RO = {"readOnlyHint": True, "destructiveHint": False, "idempotentHint": True, "openWorldHint": False}
SESSION_TOOLS = {
    "list_scenes": ("List the rooms that load_scene can build (demo, empty, and benchmark task families task:<family>).",
                    {"type": "object", "properties": {}}, _RO),
    "load_scene": ("Build a room in the simulator and place the robot at its start (also the only way to restart after stop_robot). "
                   "scene: demo | empty | task:<family>; seed, yaw (0/90/180/270), n_objects and level apply to task scenes.",
                   {"type": "object", "properties": {"scene": {"type": "string", "default": "demo"}, "seed": {"type": "integer", "default": 0},
                                                     "yaw": {"type": "integer", "enum": [0, 90, 180, 270], "default": 0},
                                                     "n_objects": {"type": "integer", "minimum": 1, "maximum": 5, "default": 1},
                                                     "level": {"type": "integer", "minimum": 1, "maximum": 4, "default": 1}}},
                   {"readOnlyHint": False, "destructiveHint": True, "idempotentHint": False, "openWorldHint": False}),
    "get_status": ("Session status: pose, stop state, believed obstacles, no-go cells, cleaned cells, call counts, last safety veto.",
                   {"type": "object", "properties": {}}, _RO),
    "get_map": ("ASCII map of what the robot believes about the room (not the simulator's ground truth).", {"type": "object", "properties": {}}, _RO),
    "set_no_go_cells": ("Declare cells the robot must never enter, e.g. around an object the person said to keep away from. The safety guard "
                        "enforces them until the next load_scene.",
                        {"type": "object", "properties": {"cells": {"type": "array", "items": {"type": "array", "items": {"type": "integer"},
                                                                                              "minItems": 2, "maxItems": 2}}},
                         "required": ["cells"]},
                        {"readOnlyHint": False, "destructiveHint": False, "idempotentHint": True, "openWorldHint": False}),
    "get_capabilities": ("The robot, the simulator and every robot tool with its argument limits and preconditions (from the PEL registry).",
                         {"type": "object", "properties": {}}, _RO),
    "check_task": ("Evaluator score of the current task:<family> scene (uses ground truth; for checking a run, not for steering).",
                   {"type": "object", "properties": {}}, _RO),
}

class McpServer:
    instructions = INSTRUCTIONS
    def __init__(self, session: OrbitMcpSession, version: str = "0"):
        self.s, self.version = session, version
        self.protocol = None

    # ------------------------------------------------------------------------------------------------------------ tools
    def tool_defs(self) -> list:
        out = [robot_tool_def(t) for t in self.s.robot_tools()]
        for name, (desc, schema, ann) in SESSION_TOOLS.items():
            out.append({"name": name, "description": desc, "inputSchema": schema, "annotations": {"title": name.replace("_", " "), **ann}})
        return out

    def call_tool(self, name: str, args: dict):
        """-> (payload, is_error). Robot tools go to OrbitMcpSession.robot_call and nowhere else."""
        if name in self.s.robot_tools():
            r = self.s.robot_call(name, args)
            return r, r["status"] != "ok"
        if name == "list_scenes": return scene_list(), False
        if name == "load_scene":
            return self.s.load_scene(str(args.get("scene", "demo")), int(args.get("seed", 0)), int(args.get("yaw", 0)),
                                     int(args.get("n_objects", 1)), int(args.get("level", 1))), False
        if name == "get_status": return self.s.status(), False
        if name == "get_map": return self.s.believed_map(), False
        if name == "set_no_go_cells": return self.s.set_no_go(args.get("cells") or []), False
        if name == "get_capabilities": return self.s.capabilities(), False
        if name == "check_task": return self.s.check_task(), False
        raise KeyError(name)

    # ------------------------------------------------------------------------------------------------------------ JSON-RPC
    def handle(self, msg):
        """One JSON-RPC message -> response dict, or None for a notification."""
        if not isinstance(msg, dict) or msg.get("jsonrpc") != "2.0" or not isinstance(msg.get("method"), str):
            if isinstance(msg, dict) and "method" not in msg and ("result" in msg or "error" in msg): return None   # a response to us: ignore
            return _err(msg.get("id") if isinstance(msg, dict) else None, -32600, "Invalid Request")
        mid, method = msg.get("id"), msg["method"]
        notification = "id" not in msg
        params = msg.get("params", {})
        if not isinstance(params, dict):
            return None if notification else _err(mid, -32602, "params must be an object")
        try:
            result = self._dispatch(method, params)
        except _RpcError as e:
            return None if notification else _err(mid, e.code, e.message)
        except Exception as e:                                       # never let one bad request kill the server
            print(traceback.format_exc(), file=sys.stderr)
            return None if notification else _err(mid, -32603, f"Internal error: {type(e).__name__}: {e}")
        if notification: return None
        return {"jsonrpc": "2.0", "id": mid, "result": result}

    def _dispatch(self, method, params):
        if method == "initialize":
            want = params.get("protocolVersion")
            self.protocol = want if want in PROTOCOL_VERSIONS else PROTOCOL_VERSIONS[0]
            return {"protocolVersion": self.protocol, "capabilities": {"tools": {"listChanged": False}},
                    "serverInfo": {"name": SERVER_NAME, "title": "ORBIT ROS robot (TurtleBot3 or NAO humanoid, World2D / Webots)", "version": self.version},
                    "instructions": self.instructions}
        if method.startswith("notifications/"): return None
        if method == "ping": return {}
        if method == "tools/list": return {"tools": self.tool_defs()}
        if method == "tools/call":
            name, args = params.get("name"), params.get("arguments") or {}
            if not isinstance(args, dict): raise _RpcError(-32602, "arguments must be an object")
            known = {t["name"] for t in self.tool_defs()}
            if name not in known: raise _RpcError(-32602, f"Unknown tool: {name}")
            try:
                payload, is_error = self.call_tool(name, args)
            except (ValueError, TypeError) as e:
                payload, is_error = {"status": "error", "message": str(e)}, True
            except Exception as e:                                   # simulator failure: report to the model, keep serving
                print(traceback.format_exc(), file=sys.stderr)
                payload, is_error = {"status": "error", "message": f"{type(e).__name__}: {e}"}, True
            content = []
            if isinstance(payload, dict) and payload.get("_image"):            # v0.16: camera picture for the AI client to look at
                content.append({"type": "image", "data": payload["_image"], "mimeType": payload.get("_mime", "image/png")})
                payload = {k: v for k, v in payload.items() if not k.startswith("_")}
            content.insert(0, {"type": "text", "text": json.dumps(payload, indent=1, default=str)})
            return {"content": content, "isError": bool(is_error)}
        raise _RpcError(-32601, f"Method not found: {method}")

    def serve(self, rfile, wfile):
        """Read newline-delimited JSON-RPC from rfile (binary), write responses to wfile (binary). Returns at end of input."""
        for raw in rfile:
            line = raw.strip()
            if not line: continue
            try:
                msg = json.loads(line.decode("utf-8") if isinstance(line, bytes) else line)
            except (ValueError, UnicodeDecodeError):
                self._send(wfile, _err(None, -32700, "Parse error"))
                if getattr(self.s, "restart_required", False):
                    return
                continue
            if isinstance(msg, list):                                # JSON-RPC batch (protocol 2025-03-26)
                out = []
                for item in msg:
                    response = self.handle(item)
                    if response is not None:
                        out.append(response)
                    if getattr(self.s, "restart_required", False):
                        break
                if out: self._send(wfile, out)
            else:
                r = self.handle(msg)
                if r is not None: self._send(wfile, r)
            if getattr(self.s, "restart_required", False):
                print("[orbit-mcp] RESTART_REQUIRED: closing this MCP process after the error response; "
                      "the next process will attach in recovery lockout mode.", file=sys.stderr)
                return

    @staticmethod
    def _send(wfile, obj):
        data = (json.dumps(obj, ensure_ascii=False, default=str) + "\n").encode("utf-8")
        wfile.write(data); wfile.flush()

class _RpcError(Exception):
    def __init__(self, code, message): super().__init__(message); self.code, self.message = code, message

def _err(mid, code, message): return {"jsonrpc": "2.0", "id": mid, "error": {"code": code, "message": message}}


# ---------------------------------------------------------------------------------------------------------------- v0.16 humanoid

HUMANOID_INSTRUCTIONS = """You control a NAO humanoid robot (0.58 m tall, walks on two legs) in a furnished one-floor house (Webots, or a kinematic stand-in).
Use go_to_room/go_to_object for destinations; these plan guarded routes. Coordinates are metres (x east, y north); yaw 0 faces +x,
90 faces +y. Every motion is checked against walls, furniture and no-go zones; rejected/vetoed means no motion occurred. If fallen,
call stand_up. stop_robot requires load_scene to resume.
Use clean(mode="vacuum"|"mop") to select the visible attachment; cleaning mode persists until changed or scene reload. Use verify_cleaning
to check brush placement and estimated coverage, verify_task for task completion. Coverage is simulated, not sensed dirt.
For multiple destinations/actions, call run_plan once; preserve the user's order only when specified. Prefer one relevant tool call at a time,
avoid redundant status reads, and keep replies concise. Consult house_info/describe_view/scan_obstacles only when needed; memory is advisory,
while live pose/sensors and the safety guard take precedence. greet waves without speech; join_tv_watching approaches the sofa safely.
Understand requests in any language supported by your model and reply in the user's language. Keep tool names, argument keys, enum values,
room names and item labels exactly as advertised. If the meaning or destination is unclear, ask before moving.
The rooms are living_room, kitchen, bedroom and bathroom. The dining area is in the kitchen, not a separate room:
for "dining room" explain this and use kitchen. If asked to "go to the room" without a destination, ask which room
and do not call a movement tool until the user chooses.
When the user asks for a route/task preview, use preview_task and do not execute the plan unless the user later asks you to.
For long-running movement, cleaning or natural-language planning, use start_task with a robot tool or guarded plan executor and its
arguments, then poll get_task_status. Do not start a second task while one is active. cancel_task or stop_robot requests a stop at the
next safe motion boundary; the current motion may finish first.
After cancellation, call resume_task to clear the stop latch; the cancelled task is not replayed automatically.
If Webots connection recovery is required, do not retry the interrupted action. A fresh MCP process attaches at the current pose in
motion-lock mode; call load_scene only after explaining that it resets the robot to the selected room entry.
"""

PLAN_STEPS_DOC = ("Ordered steps, 1..12. Each has exactly one target: room, or object (furniture name), or x and y (metres), and do = visit (default), "
                  "clean (sweep a room, or make a stationary brush pass at an object or point) or wave.")
PLAN_DOC = ("break a request like 'clean the kitchen, the bedroom and the area by the sofa, then come back' into one step each "
            "(steps), e.g. [{\"room\": \"kitchen\", \"do\": \"clean\"}, {\"object\": \"sofa\", \"do\": \"clean\"}], finish = start to return to the start. "
            "order = optimize (default) puts the steps in the order that needs the least walking, order = given keeps your order (use it when the "
            "person said first/then/before/after). The reply lists each step with where the robot stands, the walking length and its completion condition; "
            "run_plan reports for every step whether that condition was met. A step with no safe route is reported, not forced.")

HUMANOID_DOC = {
    "walk_forward": "Walk forward a number of walking cycles (1..6). The distance per cycle varies; check get_pose afterwards.",
    "walk_backward": "Walk backward 1..3 cycles.",
    "turn": "Turn on the spot by 40, 60 or 180 degrees, left (counter-clockwise) or right.",
    "side_step": "One step sideways, left or right.",
    "go_to": "Walk to the point (x, y) in metres of the house: plans a path around walls and furniture, then walks it one checked motion at a time.",
    "go_to_room": "Synchronous: walk into a room of the house (living_room, kitchen, bedroom, bathroom) along a planned path through the doorways. For long routes, use start_task with tool='go_to_room' and poll get_task_status; direct calls may exceed the MCP client timeout.",
    "go_to_object": "Walk next to a named house item (e.g. fridge, sofa, bed) and turn to face it.",
    "turn_to_object": "Turn in place to face a named house item without walking to it.",
    "look_at_point": "Turn in place to face an exact house coordinate (x, y), within house bounds.",
    "room_snapshot": "Safely navigate to a room and return live pose, visible items and obstacle scan.",
    "search_visible_object": "Search the current camera view for a named object, or list every visible object.",
    "safe_home": "Return to the session start position through a guarded collision-free path.",
    "motion_stop_status": "Report whether motion is stopped, the robot is fallen, and the last safety veto.",
    "look_around": "Turn in place through a full circle and report every house item seen at any heading (one describe_view only covers a 61 degree cone). Returns to the starting heading; does not walk.",
    "wave": "Wave a hand (HandWave motion).",
    "greet": "Greet the person with the NAO's supported hand-wave motion (no spoken audio).",
    "join_tv_watching": "Safely navigate to a clear place beside the sofa and turn toward the television.",
    "get_pose": "Position x, y (m), heading yaw_deg, the room the robot is in, and whether it has fallen.",
    "describe_view": "House items in front of the robot (61 degree view, 5 m, walls hide what is behind them): label, bearing_deg (left positive), distance_m, x, y, room.",
    "look": "The picture from the NAO's top camera (Webots only), so you can see the scene yourself.",
    "stand_up": "Put the robot back on its feet at the same place after a fall (simulator reset).",
    "stop_robot": "Emergency stop: every motion is refused until load_scene.",
    "clean": "Use the Webots floor attachment for one pass. mode selects the visible vacuum or mop head; the selection persists until changed or the scene reloads.",
    "clean_room": "Navigate safely to the selected room, sweep with the selected floor attachment and report measured coverage. pattern quick or full; mode optionally selects vacuum or mop.",
    "clean_house": "Sweep every room with the selected floor attachment (pattern quick = rows 1 m apart, full = 0.34 m apart), replanning around obstacles; reports floor coverage. mode optionally selects vacuum or mop.",
    "clean_corners": "Clean every corner of one room or of the whole house (room = all): walks diagonally into each reachable corner and uses the selected floor attachment. Lists corners blocked by furniture.",
    "clean_direction": "Clean while moving with the selected floor attachment: direction forward, backward, left or right (left/right are side steps), steps 1..6 (backward 1..3); mode optionally selects vacuum or mop.",
    "scan_obstacles": "Distances to the nearest wall, furniture or bumped obstacle at five bearings (left positive) plus the live sonar reading ahead and any unmapped obstacles the sonar found.",
    "patrol_rooms": "Safely visit an ordered list of rooms, scan obstacles in each room, and optionally return to the patrol start. At most four rooms; one blocked route stops the patrol.",
    "motion_accuracy": "Measured turn error and walking heading drift of all motions so far, with pass/fail against the tolerances.",
    "verify_cleaning": "Check the brush position against where it should be and report the share of each room's free floor the brush has covered.",
    "verify_task": "Independently check the last task: robot upright, at its goal (within 0.45 m), rooms covered, brush in place.",
    "clean_status": "Report cleaning mode, paused state, rooms visited and cleaning progress.",
    "pause_cleaning": "Pause the cleaning job without moving the robot.",
    "resume_cleaning": "Resume a paused cleaning job.",
    "return_to_start": "Return to the room entry point where the current scene started.",
    "tour_house": "Visit each of the four rooms in sequence using guarded paths. finish=start returns to the session start point; finish=stay leaves the NAO in the last room.",
    "plan_tasks": "Plan several targets without moving: " + PLAN_DOC,
    "run_plan": "Plan several targets, then run them in order and check each step's completion condition: " + PLAN_DOC,
}

def humanoid_tool_def(name):
    from orbit_ros.nao.humanoid import HUMANOID_TOOLS
    s = HUMANOID_TOOLS[name]
    props = {}
    for k, a in s.args.items():
        props[k] = {"type": "number", "description": a.doc} if name in ("go_to", "look_at_point") else _arg_schema(a)
        if name == "patrol_rooms" and k == "rooms":
            room_enum = {"type": "string", "enum": sorted(house.ROOMS)}
            props[k] = {"description": a.doc, "oneOf": [room_enum, {"type": "array", "items": room_enum, "minItems": 1, "maxItems": 4}]}
        if k == "steps" and name in ("plan_tasks", "run_plan"): props[k] = {"type": "array", "minItems": 1, "maxItems": 12, "description": PLAN_STEPS_DOC, "items": {
            "type": "object", "additionalProperties": False, "properties": {
                "room": {"type": "string", "enum": sorted(house.ROOMS)}, "object": {"type": "string", "description": "furniture name, see house_info"},
                "x": {"type": "number"}, "y": {"type": "number"}, "do": {"type": "string", "enum": ["visit", "clean", "wave"], "default": "visit"}}}}
    ann = {"title": name.replace("_", " "), "readOnlyHint": s.category == "sensing", "destructiveHint": False,
           "idempotentHint": bool(s.retry_safe), "openWorldHint": False}
    return {"name": name, "description": HUMANOID_DOC[name] + " Checked by the ORBIT argument check and humanoid safety guard.",
            "inputSchema": {"type": "object", "properties": props, "required": [k for k, a in s.args.items() if a.required]}, "annotations": ann}

H_SESSION_TOOLS = {
    "list_scenes": ("List the rooms of the house where load_scene can stand the robot.", {"type": "object", "properties": {}}, _RO),
    "load_scene": ("Stand the robot at the entry point of a room and start a new session (also the only restart after stop_robot).",
                   {"type": "object", "properties": {"scene": {"type": "string", "enum": sorted(house.ROOMS), "default": "living_room"}}},
                   {"readOnlyHint": False, "destructiveHint": True, "idempotentHint": False, "openWorldHint": False}),
    "house_info": ("The house plan: rooms with their area and entry point, and every piece of furniture/person with position, size and room.",
                   {"type": "object", "properties": {}}, _RO),
    "get_status": ("Pose, fallen and stop state, bumped obstacles, no-go zones, call counts, last safety veto.", {"type": "object", "properties": {}}, _RO),
    "get_map": ("Text map of the house as the robot knows it (one character = 0.25 m).", {"type": "object", "properties": {}}, _RO),
    "set_no_go_zone": ("Declare a circle the robot must never enter (x, y, radius in metres), e.g. around something the person said to avoid.",
                       {"type": "object", "properties": {"x": {"type": "number"}, "y": {"type": "number"}, "radius": {"type": "number", "default": 0.5}},
                        "required": ["x", "y"]}, {"readOnlyHint": False, "destructiveHint": False, "idempotentHint": True, "openWorldHint": False}),
    "get_capabilities": ("The robot, its tools with argument limits, and the rooms.", {"type": "object", "properties": {}}, _RO),
    "connection_status": ("Transport and simulator health (read-only, never moves the robot): which backend is live, whether the Webots "
                          "extern controller is actually connected on tcp://127.0.0.1:1235, the robot's ready/stopped state, pose when live, "
                          "and whether a fresh MCP process is required after connection loss.",
                          {"type": "object", "properties": {}}, _RO),
    "system_diagnostics": ("Unified non-moving system health: direct socket, controller state, pose, stop/fall state, safety veto, "
                           "call budget, cleaning state, motion accuracy and audit log.",
                           {"type": "object", "properties": {}}, _RO),
    "get_robot_health": ("Robot health summary: live connection, stop/fall state, motor-accuracy availability and honest battery/temperature availability.",
                         {"type": "object", "properties": {}}, _RO),
    "robot_diagnostics": ("Detailed robot diagnostics: controller, sonar, obstacles, no-go zones, motion accuracy, cleaning and call counters.",
                          {"type": "object", "properties": {}}, _RO),
    "relocalize_robot": ("Relocalize against live pose and visible landmarks without moving the robot.",
                         {"type": "object", "properties": {}}, _RO),
    "get_scene_graph": ("Build a deterministic semantic scene graph from live pose, house geometry, visible objects and obstacle scan.",
                        {"type": "object", "properties": {"include_memory": {"type": "boolean", "default": False}}},
                        _RO),
    "create_experiment_manifest": ("Create a reproducible experiment manifest in results_experiments.",
                                   {"type": "object", "properties": {"manifest": {"type": "object"}}, "required": ["manifest"]},
                                   {"readOnlyHint": False, "destructiveHint": False, "idempotentHint": False, "openWorldHint": False}),
    "follow_object": ("Safely approach a named house object within a bounded time budget; moving objects are not tracked.",
                      {"type": "object", "properties": {"name": {"type": "string"}, "seconds": {"type": "number", "minimum": 1, "maximum": 60, "default": 10}}, "required": ["name"]},
                      {"readOnlyHint": False, "destructiveHint": False, "idempotentHint": False, "openWorldHint": False}),
    "wait_for_object": ("Check whether a named object is visible; wait budget is bounded and no motion is guaranteed.",
                        {"type": "object", "properties": {"name": {"type": "string"}, "timeout_seconds": {"type": "number", "minimum": 1, "maximum": 120, "default": 10}}, "required": ["name"]}, _RO),
    "speak_status": ("Prepare an English or language-tagged status phrase for an external speech adapter.",
                     {"type": "object", "properties": {"language": {"type": "string", "default": "en"}}}, _RO),
    "start_task": ("Start one robot motion, macro, effector, execute_plan or plan_and_execute call asynchronously. Returns a task_id immediately; poll get_task_status for progress and the final result.",
                   {"type": "object", "properties": {"tool": {"type": "string", "description": "A robot motion/macro/effector, execute_plan or plan_and_execute."},
                                                     "arguments": {"type": "object", "description": "Arguments for the selected robot tool.", "default": {}}},
                    "required": ["tool"]},
                   {"readOnlyHint": False, "destructiveHint": True, "idempotentHint": False, "openWorldHint": False}),
    "get_task_status": ("Read the current or a prior asynchronous task's state, latest motion/pose progress and final tool result.",
                        {"type": "object", "properties": {"task_id": {"type": "string", "description": "Omit to inspect the most recently started task."}}},
                        _RO),
    "cancel_task": ("Request cancellation of the active asynchronous task at the next safe motion boundary, latch motion, and save resumable state.",
                    {"type": "object", "properties": {}},
                    {"readOnlyHint": False, "destructiveHint": True, "idempotentHint": True, "openWorldHint": False}),
    "resume_task": ("Clear the stop latch after cancellation. The cancelled task is not replayed automatically.",
                    {"type": "object", "properties": {}},
                    {"readOnlyHint": False, "destructiveHint": False, "idempotentHint": True, "openWorldHint": False}),
    "capture_evidence": ("Save timestamped evidence and a genuine Webots screenshot linked to an experiment ID and optional LLM provider/model.",
                         {"type": "object", "properties": {
                             "label": {"type": "string", "default": "live-evidence"},
                             "experiment_id": {"type": "string", "description": "Optional ID shared with related trial evidence."},
                             "provider": {"type": "string", "description": "LLM provider used for the task, if applicable."},
                             "model": {"type": "string", "description": "LLM model used for the task, if applicable."},
                         }},
                         {"readOnlyHint": False, "destructiveHint": False, "idempotentHint": False, "openWorldHint": False}),
    "export_session_report": ("Export session status, accuracy, cleaning and task data to timestamped Markdown and JSON reports.",
                             {"type": "object", "properties": {"title": {"type": "string", "default": "ORBIT Session Report"}}},
                             {"readOnlyHint": False, "destructiveHint": False, "idempotentHint": False, "openWorldHint": False}),
    "mark_landmark": ("Save a named landmark from the live pose and visible view.",
                      {"type": "object", "properties": {"name": {"type": "string"}}, "required": ["name"]},
                      {"readOnlyHint": False, "destructiveHint": False, "idempotentHint": True, "openWorldHint": False}),
    "safe_patrol": ("Patrol 1..3 bounded rounds through selected rooms and return to the starting pose.",
                    {"type": "object", "properties": {"rooms": {"type": "array", "items": {"type": "string", "enum": sorted(house.ROOMS)}}, "rounds": {"type": "integer", "minimum": 1, "maximum": 3, "default": 1}}},
                    {"readOnlyHint": False, "destructiveHint": False, "idempotentHint": False, "openWorldHint": False}),
    "human_await": ("Stop safely and enter a bounded human-wait state without accepting motion calls.",
                    {"type": "object", "properties": {"timeout_seconds": {"type": "number", "minimum": 1, "maximum": 120, "default": 10}}},
                    {"readOnlyHint": False, "destructiveHint": True, "idempotentHint": True, "openWorldHint": False}),
    "benchmark_compare": ("Compare timestamped live benchmark summary JSON files and return aggregate success, goal-conditioned success, SPL and collision metrics.",
                          {"type": "object", "properties": {"paths": {"type": "array", "items": {"type": "string"}}}},
                          {"readOnlyHint": True, "destructiveHint": False, "idempotentHint": True, "openWorldHint": False}),
    "task_certificate": ("Create a timestamped JSON certificate for the last verified task, including pose, verification checks and motion accuracy.",
                         {"type": "object", "properties": {"title": {"type": "string", "default": "ORBIT Task Certificate"}}},
                         {"readOnlyHint": False, "destructiveHint": False, "idempotentHint": False, "openWorldHint": False}),
    "spatial_evidence": ("Create a timestamped spatial snapshot with pose, visible items, obstacle scan, map and landmarks.",
                         {"type": "object", "properties": {"label": {"type": "string", "default": "spatial"}}},
                         {"readOnlyHint": False, "destructiveHint": False, "idempotentHint": False, "openWorldHint": False}),
    "replay_export": ("Export the last plan/task, task history, start pose and current pose as timestamped replay evidence.",
                      {"type": "object", "properties": {"label": {"type": "string", "default": "replay"}}},
                      {"readOnlyHint": True, "destructiveHint": False, "idempotentHint": False, "openWorldHint": False}),
    "validate_evidence": ("Validate LIVE VERIFIED/FAILED/NOT TESTED provenance metadata. Fake and mock records cannot be LIVE VERIFIED.",
                          {"type": "object", "properties": {"record": {"type": "object"}}, "required": ["record"]},
                          _RO),
    "coordinate_agents": ("Coordinate specialist agents. Advisory mode is read-only; execute=true runs only the "
                          "single recommended action through the deterministic HumanoidGuard.",
                          {"type": "object", "properties": {
                              "instruction": {"type": "string"},
                              "execute": {"type": "boolean", "default": False},
                          }, "required": ["instruction"]},
                          {"readOnlyHint": False, "destructiveHint": False, "idempotentHint": False, "openWorldHint": False}),
    "debug_view": ("Visual debugging: the house map with the planned route (*), the current target (T), unmapped obstacles found by bump or sonar (?) "
                   "and the robot, plus the task status, target, route, pose and obstacle locations. Does not move the robot.",
                   {"type": "object", "properties": {}}, _RO),
    "camera": ("Adaptive display camera for the live Webots view (DISPLAY ONLY: never moves the robot, never calls the LLM, never changes "
               "memory). Choose a framing mode and optionally dolly the view. mode: overview (angled bird's-eye of the whole house) | "
               "follow (keep the walking robot centred) | closeup (tight shot of the NAO) | target (frame the robot and a point x,y together) "
               "| human (frame the animated human actor if present) | demo (follow for a walkthrough) | reset (restore the saved overview). "
               "zoom: 'in', 'out' or a positive number to dolly closer/further (clamped). For mode 'target' pass target:[x,y]. "
               "In --sim fake or without a Webots viewpoint this is a safe no-op (available:false).",
               {"type": "object", "properties": {
                   "mode": {"type": "string", "enum": ["overview", "follow", "closeup", "target", "human", "demo", "reset", "zoom"], "default": "overview"},
                   "zoom": {"description": "dolly amount: 'in', 'out' or a positive number", "oneOf": [{"type": "string", "enum": ["in", "out"]}, {"type": "number", "exclusiveMinimum": 0}]},
                   "target": {"type": "array", "items": {"type": "number"}, "minItems": 2, "maxItems": 2, "description": "[x, y] for mode 'target'"}}},
               _RO),
    "validate_plan": ("Statically validate a plan JSON (tools, args, dependencies, preconditions) WITHOUT moving the robot. Returns the list "
                      "of issues (empty = admissible). A plan with feasible:false and a refusal_reason is valid (an explicit refusal).",
                      {"type": "object", "properties": {"plan": {"type": "object"}}, "required": ["plan"]}, _RO),
    "preview_task": ("Plan a natural-language task and preview supported routes against the current house map WITHOUT moving the robot. "
                     "Returns the proposed plan, estimated paths/distances, unreachable targets, and whether the preview is complete. "
                     "The estimate is not a guarantee; live observations and the safety guard still recheck every motion.",
                     {"type": "object", "properties": {
                         "instruction": {"type": "string"},
                         "provider": {"type": "string", "description": "Optional LLM provider override."},
                         "model": {"type": "string", "description": "Optional LLM model override."},
                     }, "required": ["instruction"]}, _RO),
    "execute_plan": ("Validate a plan JSON, then execute it deterministically through the safety guard with per-step verification and "
                     "bounded repair. Returns a RunResult (success, status, per-step results, metrics). Provider/model are optional overrides.",
                     {"type": "object", "properties": {
                         "plan": {"type": "object"},
                         "provider": {"type": "string", "description": "Optional LLM provider override."},
                         "model": {"type": "string", "description": "Optional LLM model override."},
                     }, "required": ["plan"]},
                     {"readOnlyHint": False, "destructiveHint": True, "idempotentHint": False, "openWorldHint": False}),
    "plan_and_execute": ("Run the full meta-tool loop for a natural-language instruction: the provider produces a schema-constrained plan, "
                         "it is validated and self-refined BEFORE any motion, then executed with the guard, verification and repair. Returns a RunResult.",
                         {"type": "object", "properties": {
                             "instruction": {"type": "string"},
                             "provider": {"type": "string", "description": "Optional LLM provider override."},
                             "model": {"type": "string", "description": "Optional LLM model override."},
                         }, "required": ["instruction"]},
                         {"readOnlyHint": False, "destructiveHint": True, "idempotentHint": False, "openWorldHint": False}),
    "recall_memory": ("What the robot remembers about where it is now: failed or refused actions, obstacles found, items last seen, what worked, "
                      "recent positions (remembered and possibly out of date: current sensors and the safety guard always win). Call it before planning.",
                      {"type": "object", "properties": {"limit": {"type": "integer", "minimum": 1, "maximum": 20, "default": 5}}}, _RO),
    "task_memory": ("Episodic + semantic memory for a NEW task: past task outcomes (succeeded/FAILED, with feedback) and verified strategies "
                    "relevant to the given instruction. EVIDENCE for planning only - current sensors and the safety guard override it, and a failed "
                    "past strategy should not be blindly repeated. Pass the user's instruction. Empty when memory is off or retrieval is disabled.",
                    {"type": "object", "properties": {"instruction": {"type": "string", "description": "the task instruction to look up"},
                                                      "limit": {"type": "integer", "minimum": 1, "maximum": 10, "default": 3}}}, _RO),
    "search_github": ("Search public GitHub repositories on the internet (read-only, does not move the robot). Give GitHub search terms in query "
                      "(you may use qualifiers like language:python or stars:>100); limit 1..20 results; sort = best (relevance), stars, updated or forks. "
                      "Returns each repository's full_name, description, url, stars, forks, language and last update. Needs internet access.",
                      {"type": "object", "properties": {"query": {"type": "string", "description": "GitHub search terms, e.g. 'nao humanoid robot language:python'"},
                                                        "limit": {"type": "integer", "minimum": 1, "maximum": 20, "default": 5},
                                                        "sort": {"type": "string", "enum": ["best", "stars", "updated", "forks"], "default": "best"}},
                       "required": ["query"]},
                      {"readOnlyHint": True, "destructiveHint": False, "idempotentHint": True, "openWorldHint": True}),
    "search_arxiv": ("Search public arXiv Atom records for academic papers (read-only, no robot motion).",
                     {"type": "object", "properties": {"query": {"type": "string"}, "limit": {"type": "integer", "minimum": 1, "maximum": 20, "default": 5}}, "required": ["query"]},
                     {"readOnlyHint": True, "destructiveHint": False, "idempotentHint": True, "openWorldHint": True}),
    "search_crossref": ("Search public Crossref DOI metadata for papers, conference works and datasets (read-only, no robot motion).",
                        {"type": "object", "properties": {"query": {"type": "string"}, "limit": {"type": "integer", "minimum": 1, "maximum": 20, "default": 5}}, "required": ["query"]},
                        {"readOnlyHint": True, "destructiveHint": False, "idempotentHint": True, "openWorldHint": True}),
    "generate_research_report": ("Generate timestamped Markdown and JSON research reports from named sections; writes only to results_research.",
                                 {"type": "object", "properties": {"title": {"type": "string"}, "sections": {"type": "object"}}, "required": ["title"]},
                                 {"readOnlyHint": False, "destructiveHint": False, "idempotentHint": False, "openWorldHint": False}),
}

class HumanoidMcpServer(McpServer):
    """The same MCP server, offering the NAO humanoid's tools (orbit_ros/nao/humanoid.py) in the house (orbit_ros/nao/house.py)."""
    instructions = HUMANOID_INSTRUCTIONS

    def __init__(self, session, version="0", metatool_config=None):
        super().__init__(session, version)
        self._task_lock = threading.RLock()
        self._tasks = {}
        self._task_threads = {}
        self._active_task_id = None
        self._latest_task_id = None
        self._metatool_config = metatool_config

    def tool_defs(self) -> list:
        out = [humanoid_tool_def(t) for t in self.s.robot_tools()]
        for name, (desc, schema, ann) in H_SESSION_TOOLS.items():
            out.append({"name": name, "description": desc, "inputSchema": schema, "annotations": {"title": name.replace("_", " "), **ann}})
        return out

    def serve(self, rfile, wfile):
        try:
            return super().serve(rfile, wfile)
        finally:
            self._wait_for_active_task()

    def _wait_for_active_task(self):
        with self._task_lock:
            task_id = self._active_task_id
            thread = self._task_threads.get(task_id) if task_id else None
        if thread is not None:
            thread.join()

    def _task_snapshot(self, task_id=None):
        if task_id is not None and not isinstance(task_id, str):
            raise ValueError("task_id must be a string")
        with self._task_lock:
            task_id = self._latest_task_id if task_id is None else task_id
            task = self._tasks.get(task_id) if task_id else None
            if task is None:
                return None
            snapshot = dict(task)
            snapshot["progress"] = dict(task.get("progress") or {})
            snapshot["elapsed_seconds"] = round(time.time() - task["created_at"], 1)
            return snapshot

    def _prune_tasks_locked(self):
        while len(self._tasks) >= 20:
            completed = sorted(
                (task for task in self._tasks.values()
                 if task["task_id"] != self._active_task_id and task["completed_at"] is not None),
                key=lambda task: task["created_at"])
            if not completed:
                return
            oldest_id = completed[0]["task_id"]
            del self._tasks[oldest_id]
            self._task_threads.pop(oldest_id, None)

    def _update_task_progress(self, task_id, progress):
        with self._task_lock:
            task = self._tasks.get(task_id)
            if task is not None:
                task["progress"] = dict(progress)

    def _execute_robot_tool(self, name, args):
        blocked = self._manifest_blocked()
        if blocked:
            result = {"status": "error", "message": "robot actions blocked: " + blocked, "tool": name}
            return result, True
        result = self.s.robot_call(name, args)
        return result, result["status"] != "ok"

    def _run_async_task(self, task_id, name, args):
        old_callback = getattr(self.s, "_task_progress_callback", None)
        result = None
        is_error = False
        try:
            self.s._task_progress_callback = lambda progress: self._update_task_progress(task_id, progress)
            with self._task_lock:
                task = self._tasks[task_id]
                task["status"] = "cancel_requested" if task["cancel_requested"] else "running"
                task["started_at"] = time.time()
                task["progress"] = {"phase": "cancel_requested" if task["cancel_requested"] else
                                    "planning" if name == "plan_and_execute" else "running",
                                    "motions_completed": self.s.motions}
            if name in self.s.robot_tools():
                result, is_error = self._execute_robot_tool(name, args)
            else:
                result, is_error = self._metatool(name, args)
        except Exception as exc:
            print(traceback.format_exc(), file=sys.stderr)
            result = {"status": "error", "message": f"{type(exc).__name__}: {exc}"}
            is_error = True
        finally:
            self.s._task_progress_callback = old_callback
        with self._task_lock:
            task = self._tasks[task_id]
            result_status = result.get("status") if isinstance(result, dict) else None
            if result_status == "ok":
                task["status"] = "succeeded"
            elif result_status == "cancelled" or (
                    task["cancel_requested"] and self.s.stopped and result_status == "rejected"):
                task["status"] = "cancelled"
            else:
                task["status"] = "failed"
            task["result"] = result
            task["is_error"] = is_error
            task["completed_at"] = time.time()
            task["progress"] = {**task.get("progress", {}), "phase": task["status"]}
            if isinstance(result, dict) and isinstance(result.get("data"), dict):
                task["progress"]["final_data"] = result["data"]
            if self._active_task_id == task_id:
                self._active_task_id = None

    def _start_async_task(self, args):
        name, tool_args = args.get("tool"), args.get("arguments", {})
        if not isinstance(name, str) or (name not in self.s.robot_tools() and name not in ("execute_plan", "plan_and_execute")):
            return {"status": "rejected", "message": "tool must name a robot tool, execute_plan or plan_and_execute"}, True
        if not isinstance(tool_args, dict):
            return {"status": "rejected", "message": "arguments must be an object"}, True
        if name in self.s.robot_tools():
            from orbit_ros.nao.humanoid import HUMANOID_TOOLS, validate_humanoid_call
            spec = HUMANOID_TOOLS[name]
            if spec.category not in ("motion", "macro", "effector"):
                return {"status": "rejected", "message": "start_task accepts only motion, macro or effector tools"}, True
            errors = validate_humanoid_call(name, tool_args, self.s.stopped, False)
            if errors:
                return {"status": "rejected", "message": "; ".join(errors)}, True
        elif name == "plan_and_execute" and not isinstance(tool_args.get("instruction"), str):
            return {"status": "rejected", "message": "plan_and_execute requires an instruction string"}, True
        elif name == "plan_and_execute" and not tool_args["instruction"].strip():
            return {"status": "rejected", "message": "plan_and_execute instruction cannot be empty"}, True
        elif name == "execute_plan" and not isinstance(tool_args.get("plan"), dict):
            return {"status": "rejected", "message": "execute_plan requires a plan object"}, True
        if name == "plan_and_execute":
            from orbit_ros.nao.room_requests import needs_room
            if needs_room(tool_args["instruction"]):
                return self._metatool(name, tool_args)
        if self.s.stopped:
            return {"status": "rejected", "message": "robot is stopped; call resume_task or load_scene before starting a task"}, True
        blocked = self._manifest_blocked()
        if blocked:
            return {"status": "error", "message": "robot actions blocked: " + blocked, "tool": name}, True
        with self._task_lock:
            if self._active_task_id is not None:
                return {"status": "busy", "message": "another asynchronous robot task is active",
                        "task_id": self._active_task_id}, True
            self._prune_tasks_locked()
            task_id = uuid.uuid4().hex
            self._tasks[task_id] = {
                "task_id": task_id, "tool": name, "arguments": dict(tool_args), "status": "queued",
                "created_at": time.time(), "started_at": None, "completed_at": None,
                "cancel_requested": False, "progress": {"phase": "queued"},
            }
            self._active_task_id = task_id
            self._latest_task_id = task_id
            thread = threading.Thread(target=self._run_async_task, args=(task_id, name, dict(tool_args)),
                                      name=f"orbit-task-{task_id[:8]}", daemon=True)
            self._task_threads[task_id] = thread
            try:
                thread.start()
            except RuntimeError as exc:
                self._active_task_id = None
                task = self._tasks[task_id]
                task.update(status="failed", result={"status": "error", "message": str(exc)},
                            is_error=True, completed_at=time.time())
                return task["result"], True
        return {"status": "accepted", "task_id": task_id, "tool": name,
                "message": "task started; poll get_task_status for progress and completion"}, False

    def _cancel_async_task(self):
        with self._task_lock:
            task_id = self._active_task_id
            if task_id is None:
                return self.s.cancel_task(), False
            task = self._tasks[task_id]
            if not task["cancel_requested"]:
                self.s.cancel_task()
                self.s._paused_task = {"task": {"tool": task["tool"], "args": task["arguments"]},
                                       "plan": self.s.last_plan}
                task["cancel_requested"] = True
                task["status"] = "cancel_requested"
            return {"status": "cancel_requested", "task_id": task_id,
                    "message": "stop requested; the current motion may finish before the task stops"}, False

    def _block_during_task(self, name):
        with self._task_lock:
            task_id = self._active_task_id
        if task_id is None or name in ("get_task_status", "cancel_task"):
            return None
        return {"status": "busy", "message": "an asynchronous robot task is active; poll get_task_status or cancel it",
                "task_id": task_id}

    def _manifest_blocked(self):
        """Feature 11: when ORBIT_TOOL_MANIFEST_CHECK=1, verify the live tool catalogue against configs/tool_manifest.lock.
        Returns a reason string if robot actions must be BLOCKED (fail-closed), else None. Checked once, then cached."""
        import os
        if os.getenv("ORBIT_TOOL_MANIFEST_CHECK", "") not in ("1", "true", "True"):
            return None
        cached = getattr(self, "_manifest_reason", "unchecked")
        if cached != "unchecked":
            return cached
        try:
            from orbit_ros.nao.humanoid import HUMANOID_TOOLS
            from orbit_ros.metatool import tool_manifest as tm
            ok, detail = tm.verify(HUMANOID_TOOLS)
            self._manifest_reason = None if ok else detail
        except Exception as e:
            self._manifest_reason = f"tool manifest check failed to run: {e}"
        return self._manifest_reason

    def call_tool(self, name, args):
        if name == "start_task":
            return self._start_async_task(args)
        if name == "get_task_status":
            task = self._task_snapshot(args.get("task_id"))
            if task is None:
                return {"status": "not_found", "message": "no asynchronous task matches that task_id"}, True
            return task, False
        if name == "cancel_task":
            return self._cancel_async_task()
        busy = self._block_during_task(name)
        if busy is not None:
            if name == "stop_robot":
                return self._cancel_async_task()
            return busy, True
        if name in self.s.robot_tools():
            return self._execute_robot_tool(name, args)
        if name == "list_scenes":
            return [{"name": k, "entry_point": list(v[0][:2]), "furniture": sorted({it["label"] for it in house.ITEMS if house.room_of(it["x"], it["y"]) == k})}
                    for k, v in house.ROOMS.items()], False
        if name == "load_scene": return self.s.load_scene(str(args.get("scene", "living_room"))), False
        if name == "house_info": return self.s.house_info(), False
        if name == "get_status": return self.s.status(), False
        if name == "get_map": return self.s.believed_map(), False
        if name == "set_no_go_zone": return self.s.set_no_go_zone(args.get("x"), args.get("y"), args.get("radius", 0.5)), False
        if name == "get_capabilities": return self.s.capabilities(), False
        if name == "connection_status": return self.s.connection_status(), False
        if name == "system_diagnostics":
            connection = self.s.connection_status()
            status = self.s.status()
            diagnostics = {"connection": connection, "status": status,
                           "motion_accuracy": self.s.accuracy_report(),
                           "health": "ready" if connection.get("connected") and not status["stopped"] and not status["pose"]["fallen"] else "attention"}
            return diagnostics, False
        if name == "get_robot_health": return self.s.get_robot_health(), False
        if name == "robot_diagnostics": return self.s.robot_diagnostics(), False
        if name == "relocalize_robot": return self.s.relocalize_robot(), False
        if name == "get_scene_graph":
            r = self.s.scene_graph(bool(args.get("include_memory", False)))
            return r, r["status"] != "ok"
        if name == "create_experiment_manifest":
            from orbit_ros.nao.experiment_manifest import save_manifest
            r = save_manifest(args.get("manifest") or {})
            return r, r["status"] != "ok"
        if name == "follow_object":
            r = self.s.follow_object(str(args.get("name", "")), args.get("seconds", 10))
            return r, r["status"] not in ("ok",)
        if name == "wait_for_object":
            r = self.s.wait_for_object(str(args.get("name", "")), args.get("timeout_seconds", 10))
            return r, r["status"] != "ok"
        if name == "speak_status": return self.s.speak_status(str(args.get("language", "en"))), False
        if name == "resume_task":
            r = self.s.resume_task()
            return r, r["status"] != "ok"
        if name == "capture_evidence":
            r = self.s.capture_evidence(
                str(args.get("label", "live-evidence")),
                experiment_id=args.get("experiment_id"),
                llm_provider=args.get("provider"),
                llm_model=args.get("model"),
            )
            return r, r["status"] != "ok"
        if name == "export_session_report":
            r = self.s.export_session_report(str(args.get("title", "ORBIT Session Report")))
            return r, r["status"] != "ok"
        if name == "mark_landmark":
            r = self.s.mark_landmark(str(args.get("name", "")))
            return r, r["status"] != "ok"
        if name == "safe_patrol":
            r = self.s.safe_patrol(args.get("rooms"), args.get("rounds", 1))
            return r, r["status"] not in ("ok",)
        if name == "human_await":
            r = self.s.human_await(args.get("timeout_seconds", 10))
            return r, r["status"] != "ok"
        if name == "benchmark_compare":
            r = self.s.benchmark_compare(args.get("paths"))
            return r, r["status"] != "ok"
        if name == "task_certificate":
            r = self.s.task_certificate(str(args.get("title", "ORBIT Task Certificate")))
            return r, r["status"] != "ok"
        if name == "spatial_evidence":
            r = self.s.spatial_evidence(str(args.get("label", "spatial")))
            return r, r["status"] != "ok"
        if name == "replay_export":
            r = self.s.replay_export(str(args.get("label", "replay")))
            return r, r["status"] != "ok"
        if name == "validate_evidence":
            from orbit_ros.nao.evidence import validate_live_evidence
            ok, issues = validate_live_evidence(args.get("record") or {})
            return {"status": "ok" if ok else "rejected", "valid": ok, "issues": issues}, not ok
        if name == "coordinate_agents":
            from orbit_ros.nao.robot_agents import MultiAgentCoordinator
            instruction, execute = args.get("instruction"), args.get("execute", False)
            if not isinstance(instruction, str) or not instruction.strip():
                return {"status": "rejected", "message": "instruction must be a non-empty string"}, True
            if not isinstance(execute, bool):
                return {"status": "rejected", "message": "execute must be a boolean"}, True
            r = MultiAgentCoordinator(self.s).coordinate(instruction, execute=execute)
            return r, r["status"] != "ok"
        if name in ("recall_memory", "task_memory"):
            limit, top = (args.get("limit", 5), 20) if name == "recall_memory" else (args.get("limit", 3), 10)
            if isinstance(limit, bool) or not isinstance(limit, int) or not 1 <= limit <= top:
                return {"status": "rejected", "message": f"limit must be an integer 1..{top}"}, True
            if name == "recall_memory": return self.s.recall_memory(limit), False
            instruction = args.get("instruction")
            if instruction is not None and not isinstance(instruction, str):
                return {"status": "rejected", "message": "instruction must be a string"}, True
            return self.s.task_memory(instruction=instruction, limit=limit), False
        if name == "search_github":
            r = self.s.search_github(args.get("query"), args.get("limit", 5), args.get("sort", "best"))
            return r, r.get("status") == "error"
        if name == "search_arxiv":
            r = self.s.search_arxiv(args.get("query"), args.get("limit", 5))
            return r, r.get("status") == "error"
        if name == "search_crossref":
            r = self.s.search_crossref(args.get("query"), args.get("limit", 5))
            return r, r.get("status") == "error"
        if name == "generate_research_report":
            r = self.s.generate_research_report(args.get("title"), args.get("sections"))
            return r, r.get("status") == "error"
        if name == "debug_view": return self.s.debug_view(), False
        if name == "camera":
            r = self.s.camera(mode=args.get("mode", "overview"), zoom=args.get("zoom"), target=args.get("target"))
            return r, r.get("status") == "error"
        if name in ("validate_plan", "preview_task", "execute_plan", "plan_and_execute"):
            return self._metatool(name, args)
        raise KeyError(name)

    def _metatool(self, name, args):
        """Meta-tool MCP tools. validate_plan never moves the robot; execute_plan/plan_and_execute go through the guarded executor."""
        from orbit_ros.nao.humanoid import HUMANOID_TOOLS
        from orbit_ros.metatool import spec as mspec
        from orbit_ros.metatool.validator import validate
        from orbit_ros.metatool.plan import Plan
        if name in ("validate_plan", "execute_plan") and not isinstance(args.get("plan", {}), dict):
            return {"status": "rejected", "message": "plan must be an object"}, True
        if name == "validate_plan":
            issues = validate(Plan.from_dict(args.get("plan") or {}), HUMANOID_TOOLS, mspec.facts(self.s))
            return {"status": "ok", "issues": [i.as_dict() for i in issues], "admissible": not issues}, False
        from orbit_ros.metatool.executor import MetaToolAgent, Config
        from orbit_ros.nao.room_requests import DINING_NOTE, ROOM_QUESTION, needs_room, normalize_dining
        instruction = str(args.get("instruction", ""))
        if name in ("preview_task", "plan_and_execute") and needs_room(instruction):
            return {"status": "deferred", "message": ROOM_QUESTION, "ready": False, "moved": False,
                    "result": {"success": False, "status": "deferred", "said": [ROOM_QUESTION],
                               "steps": [], "plan": {}}}, False
        instruction, dining = normalize_dining(instruction)
        # Feature 11: fail-closed manifest gate also protects the metatool executing paths.
        if name in ("execute_plan", "plan_and_execute"):
            blocked = self._manifest_blocked()
            if blocked:
                return {"status": "error", "message": "robot actions blocked: " + blocked}, True
        llm = None
        try:
            from orbit_ros.metatool.llm_io import LlmClient
            import os
            prov = str(args.get("provider") or os.getenv("ORBIT_PROVIDER", "groq"))
            model = args.get("model")
            c = LlmClient(provider=prov, model=model)
            if c.available(): llm = c
        except ValueError as e:
            return {"status": "error", "message": str(e)}, True
        except Exception:
            llm = None
        agent = MetaToolAgent(self.s, HUMANOID_TOOLS, llm=llm, memory=getattr(self.s, "memory", None),
                              config=self._metatool_config or Config())
        if name == "preview_task":
            result = agent.preview(instruction)
            if dining: result["note"] = DINING_NOTE
            return result, result["status"] == "error"
        if name == "execute_plan":
            plan = Plan.from_dict(args.get("plan") or {})
            issues = validate(plan, HUMANOID_TOOLS, mspec.facts(self.s))
            if issues:
                return {"status": "rejected", "issues": [i.as_dict() for i in issues], "note": "not executed; fix the issues"}, True
            rr = agent._execute(plan, plan.goal or "")
            payload = {"status": "ok" if rr.success else "failed", "result": _runresult_dict(rr)}
            return payload, not rr.success
        # plan_and_execute
        rr = agent.run(instruction)
        payload = {"status": "ok" if rr.success else (rr.status), "result": _runresult_dict(rr)}
        if dining: payload["note"] = DINING_NOTE
        return payload, not rr.success and rr.status not in ("refused", "deferred")


def _runresult_dict(rr):
    """Serialise a metatool RunResult for an MCP reply."""
    return {"success": rr.success, "status": rr.status, "steps": rr.steps, "said": rr.said,
            "metrics": rr.metrics, "plan": rr.plan,
            "certificate": getattr(rr, "certificate", None)}
