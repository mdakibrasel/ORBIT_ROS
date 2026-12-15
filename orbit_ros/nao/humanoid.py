"""ORBIT humanoid (v0.16): a NAO humanoid robot in a furnished house in Webots, controlled in natural language through MCP.

    s = HumanoidSession(sim="fake")      # or "webots": Webots R2027a extern controller, world webots/worlds/orbit_house.wbt
    s.load_scene("living_room")          # start room; the house itself is orbit_ros/nao/house.py
    s.robot_call("walk_forward", {"steps": 2})     # -> {"status": "ok" | "rejected" | "vetoed" | "failed" | "error", ...}

The humanoid walks with Webots' own NAO motion files (Forwards, TurnLeft40/60/180, TurnRight40/60, SideStepLeft/Right, Backwards, HandWave), which
the Webots installation ships in projects/robots/softbank/nao/motions. A walk is open-loop: the server reads the pose back from the
simulator after every motion instead of assuming how far the robot went.

One path from an MCP tool call to the robot:

    offered tool -> call budget -> typed argument check (HUMANOID_TOOLS, built with orbit_ros.nao.toolspec Arg/ToolSpec) -> preconditions
    (not stopped, not fallen) -> HumanoidGuard (room bounds, believed objects, no-go zones, predicted from the REPORTED pose) -> motion

go_to / go_to_room / go_to_object plan a path through the house map (orbit_ros/nao/house.py, A* around walls and furniture) and walk it
as single motions; every motion is checked again before it is played.

The robot knows the house map (walls and furniture footprints), as a home robot with a map would; bumps add unknown obstacles.
Perception: describe_view lists the furniture inside the NAO's top-camera field of view (61 degrees, 5 m, not behind walls), computed
from the house map (perception "map", not image recognition). `look` returns the real camera picture in Webots so the AI client can
see it. The FakeNao backend is a kinematic stand-in used by the tests; it says nothing about how the real NAO walks.
"""
from __future__ import annotations
import base64, copy, itertools, json, math, os, sys, threading, time, uuid
from orbit_ros.nao.toolspec import Arg, ToolSpec
from . import house

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
NAO_Z = 0.334                    # standing height of the NAO's origin above the floor (Webots Nao.proto)


def controller_endpoint():
    """(host, port, url) of the Webots extern controller endpoint this process uses (orbit_ros.ports)."""
    from orbit_ros import ports
    return ports.endpoint()
FOV_DEG, VIEW_RANGE = 61.0, 5.0  # NAO top camera horizontal field of view; recognition range used here
ROBOT_R = 0.2                    # footprint radius used by the guard
MARGIN = 0.10                    # extra clearance the guard keeps
# Standing gap (robot centre to table edge) for a manipulation pose only. The NAO's legs and hips reach about 0.1 m from its
# centre and the 0.36 m tabletop is below its shoulders; at 0.24 m the box sat at the very edge of the right arm's reach.
MOTIONS = {"forward": "Forwards.motion", "backward": "Backwards.motion", "turn_left_40": "TurnLeft40.motion",
           "turn_left_60": "TurnLeft60.motion", "turn_left_180": "TurnLeft180.motion", "turn_right_40": "TurnRight40.motion",
           "turn_right_60": "TurnRight60.motion", "side_left": "SideStepLeft.motion", "side_right": "SideStepRight.motion",
           "wave": "HandWave.motion",
           # Cyberbotics' long-stride gait: ~0.45 m per clip at 6.5 cm/s (live: 0.905 m in 2 clips, 5 mm drift, 0.2 deg tilt,
           # no fall). Used only on open straight stretches (see HumanoidSession._gait_for).
           "forward_long": "Forwards50.motion",
           # Short steps for the last centimetres at a table: the same recorded gait with its stride scaled about the first
           # (standing) frame. Forward/backward scale only the hip, knee and ankle pitch, so the side-to-side weight shift
           # that balances the robot is unchanged; side steps scale every leg joint.
           "forward_short": ("Forwards.motion", 0.45, "pitch"), "backward_short": ("Backwards.motion", 0.45, "pitch"),
           "side_left_short": ("SideStepLeft.motion", 0.6, "all"), "side_right_short": ("SideStepRight.motion", 0.6, "all"),
           # The finest lateral correction at a table: the pinch's reachable band with a box in hand is narrower than one
           # short side step (live return to table 1: 16 steps alternating between 4 cm either side of it).
           "side_left_tiny": ("SideStepLeft.motion", 0.35, "all"), "side_right_tiny": ("SideStepRight.motion", 0.35, "all"),
           # A single 20-degree turn: the 40-degree clip at half amplitude about its standing frame. Before it, a 20-degree
           # heading fix was 60 left + 40 right, a visible swing past the heading and back (the walk "zigzagged").
           "turn_left_20": ("TurnLeft40.motion", 0.5, "all"), "turn_right_20": ("TurnRight40.motion", 0.5, "all")}
# Head yaw/pitch aim both head cameras (camera and sensor operations); the rest are arm, hand and leg joints.
JOINT_NAMES = ("HeadYaw", "HeadPitch") + tuple(side + part for side in ("L", "R") for part in (
    "ShoulderPitch", "ShoulderRoll", "ElbowYaw", "ElbowRoll", "WristYaw",
    *(f"Phalanx{i}" for i in range(1, 9)),
    "HipYawPitch", "HipRoll", "HipPitch", "KneePitch", "AnklePitch", "AnkleRoll"))
# Upper bounds the guard assumes for one motion (metres in the robot frame: forward, left). Real steps are shorter; the guard is conservative.
REACH = {"forward": (0.40, 0.0), "forward_long": (0.60, 0.0), "backward": (-0.30, 0.0), "side_left": (0.0, 0.20), "side_right": (0.0, -0.20),
         "forward_short": (0.20, 0.0), "backward_short": (-0.15, 0.0), "side_left_short": (0.0, 0.12), "side_right_short": (0.0, -0.12),
         "side_left_tiny": (0.0, 0.08), "side_right_tiny": (0.0, -0.08)}
TURN_DEG = {"turn_left_20": 20, "turn_left_40": 40, "turn_left_60": 60, "turn_left_180": 180, "turn_right_20": -20, "turn_right_40": -40,
            "turn_right_60": -60}
BRUSH_D, BRUSH_R, CELL = 0.32, 0.18, 0.2    # brush centre ahead of the robot, brush radius, coverage grid cell (m)
BRUSH_HALF_LEN, BRUSH_HALF_W = 0.17, 0.125  # CleaningBrush.proto plate: 0.34 m long (centre BRUSH_D ahead), 0.25 m wide
BRUSH_MARGIN = 0.02                         # the deployed plate keeps this gap from walls, furniture and no-go zones (m)
BRUSH_TOL = 0.05                            # allowed gap between the brush's expected and measured position (m)
TURN_TOL, DRIFT_TOL = 15.0, 10.0            # accuracy limits: mean turn error and walking heading drift (degrees)
VISION_NAV = os.environ.get("ORBIT_VISION_NAV", "1") != "0"   # check every walking stride with the lower head camera
SONAR_HALF_CONE_DEG = 30                    # half-width of the sonar cone ahead (NAO's two chest sonars together)
SONAR_OBS_MAX_W = 0.45                      # widest obstacle remembered from one echo (m): a far echo must not close a corridor
SONAR_STOP = 0.8                            # an unmapped thing closer than this in front of the robot stops a forward step
# Each chest sonar's field, degrees from the heading (NAO proto: Sonar/Left yawed +25.8 deg, aperture 1.04 rad = +-29.8 deg,
# so -4 .. +55.6; Sonar/Right mirrored), +5 deg margin. Until 2026-12-08 the guard explained echoes only with map rays
# within +-45 deg: a mapped table 50 deg to the side answered the left sonar and was taken for an unknown obstacle (live:
# box_routes4 route 2 -> 4 stopped 0.66 m from table 4 with the box in the hand; fix log #102).
SONAR_MOUNT_YAW_DEG, SONAR_HALF_APERTURE_DEG = 25.8, 29.8
SONAR_FIELD_DEG = {"left": (-10, 60), "right": (-60, 10), "ahead": (-60, 60)}   # "ahead": only the nearest echo is known
LED_NAMES = ("ChestBoard/Led", "Face/Led/Left", "Face/Led/Right", "Ears/Led/Left", "Ears/Led/Right", "LFoot/Led", "RFoot/Led")
COMMAND_EYE_LEDS = ("Face/Led/Left", "Face/Led/Right")
COMMAND_AUX_LEDS = ("ChestBoard/Led", "LFoot/Led", "RFoot/Led")
COMMAND_EAR_LEDS = ("Ears/Led/Left", "Ears/Led/Right")
COMMAND_EYE_IDLE, COMMAND_EYE_ACTIVE = 0xFF0000, 0x00FF00
COMMAND_AUX_ACTIVE = 0xFFFFFF
# The chest button glows whenever the robot is idle (2026-12-06, matching the station's always-on RGB): cyan, set once when
# the session connects if the chest LED is dark. A value the user sets with set_led stays (it is what a command restores).
CHEST_IDLE_GLOW = 0x00B4FF
# Webots models each ear as eight blue segments controlled by an 8-bit mask.
COMMAND_EAR_ACTIVE = 0xFF
# Share of a room's reachable floor (cells the plate can reach with the robot standing clear: _free_cells) the plate must have
# passed over. "full" (the default) = rows one plate width apart from the closest safe stand at the walls, a wall-edge pass
# and a gap fill for corners and pockets beside furniture; "quick" = a fast partial sweep, only when asked for.
COVERAGE_OK = {"quick": 0.34, "full": 0.9}
                                            # because the safety clearance keeps the robot (and so the brush) away from furniture
SWEEP_SPACING = {"quick": 1.0, "full": 0.22}   # full: rows closer than the plate's 0.25 m width, so walking drift leaves no strip
PLAN_DO, MAX_PLAN_STEPS = ("visit", "clean", "wave"), 12

# --------------------------------------------------------------------------------------------------------------- tool registry
HUMANOID_TOOLS = {s.name: s for s in (
    ToolSpec("walk_forward", "motion", {"steps": Arg("int", min=1, max=6, doc="walking cycles (Forwards.motion each)")}, ("not_stopped", "upright"), side_effect=True),
    ToolSpec("walk_backward", "motion", {"steps": Arg("int", min=1, max=3, doc="backward walking cycles")}, ("not_stopped", "upright"), side_effect=True),
    ToolSpec("turn", "motion", {"direction": Arg("enum", values=("left", "right")), "degrees": Arg("enum", values=(40, 60, 180))},
             ("not_stopped", "upright"), side_effect=True),
    ToolSpec("side_step", "motion", {"direction": Arg("enum", values=("left", "right"))}, ("not_stopped", "upright"), side_effect=True),
    ToolSpec("go_to", "macro", {"x": Arg("any", doc="metres"), "y": Arg("any", doc="metres")}, ("not_stopped", "upright"), side_effect=True),
    ToolSpec("go_to_room", "macro", {"room": Arg("enum", values=tuple(house.ROOMS))}, ("not_stopped", "upright"), side_effect=True),
    ToolSpec("go_to_object", "macro", {"name": Arg("enum", values=tuple(sorted({it["label"] for it in house.ITEMS}))),
                                       "distance": Arg("enum", values=("near", "view"), required=False)},
             ("not_stopped", "upright"), side_effect=True),
    ToolSpec("visit_tables", "macro", {"route": Arg("any", doc="ordered table numbers, e.g. [1, 3, 1, 4, 1, 2, 1]; 1..20 entries")},
             ("not_stopped", "upright"), side_effect=True),
    ToolSpec("go_to_table", "macro", {"table": Arg("int", min=1, max=len(house.TABLES),
                                                   doc=f"available table number, 1..{len(house.TABLES)}"),
                                      "from_table": Arg("int", min=1, max=len(house.TABLES), required=False,
                                                        doc="start from this table number first (walk there if not already there)")},
             ("not_stopped", "upright"), side_effect=True,
             prompt="go to table number N; go from table N to table M"),
    ToolSpec("choose_box_colour", "sensing", {"colour": Arg("enum", values=tuple(house.CHOCOLATE_COLOURS)),
                                              "table": Arg("int", min=1, max=len(house.TABLES), required=False,
                                                           doc="choose the box on this table; default the nearest one")},
             ("not_stopped",), retry_safe=True,
             prompt="choose / select the red (blue, green, yellow, purple, orange) chocolate box"),
    ToolSpec("turn_to_object", "macro", {"name": Arg("enum", values=tuple(sorted({it["label"] for it in house.ITEMS})))}, ("not_stopped", "upright"), side_effect=True),
    ToolSpec("look_at_point", "macro", {"x": Arg("any", doc="world x coordinate in metres"), "y": Arg("any", doc="world y coordinate in metres")},
             ("not_stopped", "upright"), side_effect=True),
    ToolSpec("room_snapshot", "macro", {"room": Arg("enum", values=tuple(house.ROOMS), required=False)},
             ("not_stopped", "upright"), side_effect=True),
    ToolSpec("search_visible_object", "sensing", {"name": Arg("enum", values=tuple(sorted({it["label"] for it in house.ITEMS})), required=False)},
             ("not_stopped",), retry_safe=True),
    ToolSpec("safe_home", "macro", {}, ("not_stopped", "upright"), side_effect=True),
    ToolSpec("motion_stop_status", "sensing", {}, (), retry_safe=True),
    ToolSpec("look_around", "macro", {}, ("not_stopped", "upright"), side_effect=True, retry_safe=True),
    ToolSpec("wave", "effector", {}, ("not_stopped", "upright"), side_effect=True, retry_safe=True),
    ToolSpec("smooth_motion", "motion", {"motion": Arg("enum", values=tuple(m for m in MOTIONS if not m.endswith(("_short", "_tiny")))),
                                         "experimental": Arg("enum", values=(True,), doc="must be true; simulation-only")},
             ("not_stopped", "upright"), side_effect=True),
    ToolSpec("move_joints", "effector", {"targets": Arg("any", doc="joint name to target angle in radians"),
                                         "duration_s": Arg("any", doc="trajectory duration in seconds, 1..10"),
                                         "experimental": Arg("enum", values=(True,), doc="must be true; simulation-only")},
             ("not_stopped", "upright"), side_effect=True),
    ToolSpec("reach_point", "effector", {"x": Arg("any", doc="world x in metres"),
                                          "y": Arg("any", doc="world y in metres"),
                                          "z": Arg("any", doc="world z in metres"),
                                          "protect_object": Arg("enum", values=("TV remote",), required=False,
                                                                doc="stop on contact with or displacement of this object"),
                                          "experimental": Arg("enum", values=(True,), doc="must be true; simulation-only")},
             ("not_stopped", "upright"), side_effect=True),
    ToolSpec("test_grasp", "effector", {"experimental": Arg("enum", values=(True,), doc="must be true; simulation-only")},
             ("not_stopped", "upright"), side_effect=True),
    ToolSpec("transfer_chocolate_box", "effector", {"colour": Arg("enum", values=tuple(house.CHOCOLATE_COLOURS)),
                                                     "from_table": Arg("int", min=1, max=len(house.TABLES)),
                                                     "to_table": Arg("int", min=1, max=len(house.TABLES)),
                                                     "experimental": Arg("enum", values=(True,), doc="must be true; simulation-only")},
             ("not_stopped", "upright"), side_effect=True),
    ToolSpec("survey_boxes", "macro", {"table": Arg("int", min=1, max=len(house.TABLES), required=False)},
             ("not_stopped", "upright"), side_effect=True),
    ToolSpec("greet", "effector", {}, ("not_stopped", "upright"), side_effect=True, retry_safe=True),
    ToolSpec("join_tv_watching", "macro", {}, ("not_stopped", "upright"), side_effect=True),
    ToolSpec("get_pose", "sensing", {}, (), retry_safe=True),
    ToolSpec("get_joint_positions", "sensing", {}, (), retry_safe=True),
    ToolSpec("describe_view", "sensing", {}, ("not_stopped",), retry_safe=True),
    ToolSpec("look", "sensing", {}, ("not_stopped",), retry_safe=True),
    ToolSpec("detect_objects", "sensing", {}, ("not_stopped",), retry_safe=True,
             prompt="identify object name from top camera image"),
    ToolSpec("set_led", "control", {"device": Arg("enum", values=LED_NAMES),
                                     "value": Arg("int", min=0, max=0xFFFFFF,
                                                  doc="RGB 0xRRGGBB; ears use blue brightness 0..255")},
             (), side_effect=True, retry_safe=True),
    ToolSpec("return_chocolate_box", "effector", {"colour": Arg("enum", values=tuple(house.CHOCOLATE_COLOURS)),
                                                   "home_table": Arg("int", min=1, max=len(house.TABLES), required=False,
                                                                     doc="the box's original table; needed only if several boxes of that colour were moved"),
                                                   "experimental": Arg("enum", values=(True,), doc="must be true; simulation-only")},
             ("not_stopped", "upright"), side_effect=True),
    ToolSpec("object_locations", "sensing", {}, (), retry_safe=True),
    ToolSpec("recover_missing_boxes", "effector", {"table": Arg("int", min=1, max=len(house.TABLES), doc="the table to check and restore"),
                                                    "experimental": Arg("enum", values=(True,), doc="must be true; simulation-only")},
             ("not_stopped", "upright"), side_effect=True),
    ToolSpec("clean", "motion", {"mode": Arg("enum", values=("vacuum", "mop"))}, ("not_stopped", "upright"), side_effect=True),
    ToolSpec("clean_room", "macro", {"room": Arg("enum", values=tuple(house.ROOMS)),
                                     "pattern": Arg("enum", values=("quick", "full"), required=False),
                                     "mode": Arg("enum", values=("vacuum", "mop"), required=False)},
             ("not_stopped", "upright"), side_effect=True),
    ToolSpec("clean_house", "macro", {"pattern": Arg("enum", values=("quick", "full"), required=False),
                                      "mode": Arg("enum", values=("vacuum", "mop"), required=False)}, ("not_stopped", "upright"), side_effect=True),
    ToolSpec("clean_corners", "macro", {"room": Arg("enum", values=("all",) + tuple(house.ROOMS), required=False),
                                        "mode": Arg("enum", values=("vacuum", "mop"), required=False)}, ("not_stopped", "upright"), side_effect=True),
    ToolSpec("clean_direction", "motion", {"direction": Arg("enum", values=("forward", "backward", "left", "right")),
                                           "steps": Arg("int", min=1, max=6, required=False),
                                           "mode": Arg("enum", values=("vacuum", "mop"), required=False)}, ("not_stopped", "upright"), side_effect=True),
    ToolSpec("scan_obstacles", "sensing", {}, ("not_stopped",), retry_safe=True),
    ToolSpec("patrol_rooms", "macro", {"rooms": Arg("any", required=False, doc="ordered room names; omit to patrol all rooms"),
                                       "stop_at_start": Arg("enum", values=(True, False), required=False)},
             ("not_stopped", "upright"), side_effect=True),
    ToolSpec("motion_accuracy", "sensing", {}, (), retry_safe=True),
    ToolSpec("verify_cleaning", "sensing", {}, (), retry_safe=True),
    ToolSpec("verify_task", "sensing", {}, (), retry_safe=True),
    ToolSpec("clean_status", "sensing", {}, (), retry_safe=True),
    ToolSpec("pause_cleaning", "safety", {}, (), side_effect=True, retry_safe=True),
    ToolSpec("resume_cleaning", "safety", {}, (), side_effect=True, retry_safe=True),
    ToolSpec("return_to_start", "macro", {}, ("not_stopped", "upright"), side_effect=True),
    ToolSpec("go_to_station", "macro", {}, ("not_stopped", "upright"), side_effect=True),
    ToolSpec("dock_status", "sensing", {}, (), retry_safe=True),
    ToolSpec("tour_house", "macro", {"finish": Arg("enum", values=("stay", "start"), required=False)},
             ("not_stopped", "upright"), side_effect=True),
    ToolSpec("plan_tasks", "sensing", {"steps": Arg("any", doc="ordered list of steps"), "order": Arg("enum", values=("optimize", "given"), required=False),
                                       "finish": Arg("enum", values=("stay", "start"), required=False), "pattern": Arg("enum", values=("quick", "full"), required=False)},
             ("not_stopped",), retry_safe=True),
    ToolSpec("run_plan", "macro", {"steps": Arg("any", doc="ordered list of steps"), "order": Arg("enum", values=("optimize", "given"), required=False),
                                   "finish": Arg("enum", values=("stay", "start"), required=False), "pattern": Arg("enum", values=("quick", "full"), required=False)},
             ("not_stopped", "upright"), side_effect=True),
    ToolSpec("stand_up", "safety", {}, ("not_stopped",), side_effect=True),
    ToolSpec("dance", "effector", {}, ("not_stopped", "upright"), side_effect=True),
    ToolSpec("tai_chi", "effector", {}, ("not_stopped", "upright"), side_effect=True),
    ToolSpec("sit_down", "effector", {}, ("not_stopped", "upright"), side_effect=True),
    ToolSpec("lie_down", "effector", {"experimental": Arg("enum", values=(True,), doc="must be true: getting up from the back is not verified")},
             ("not_stopped",), side_effect=True),
    ToolSpec("stop_robot", "safety", {}, (), side_effect=True, retry_safe=True),
)}

def validate_plan_steps(steps) -> list:
    """Argument check for plan_tasks / run_plan: 1..12 steps, each with exactly one target (room, object, or x and y) and an optional do."""
    if not isinstance(steps, list) or not 1 <= len(steps) <= MAX_PLAN_STEPS: return [f"steps must be a list of 1..{MAX_PLAN_STEPS} steps"]
    out, objects = [], {it["label"] for it in house.ITEMS}
    for n, s in enumerate(steps, 1):
        if not isinstance(s, dict): out.append(f"step {n} must be an object"); continue
        if set(s) - {"room", "object", "x", "y", "do"}: out.append(f"step {n} may only have room, object, x, y, do"); continue
        kinds = [k for k in ("room", "object") if k in s] + (["point"] if "x" in s or "y" in s else [])
        if len(kinds) != 1: out.append(f"step {n} needs exactly one target: room, object, or x and y"); continue
        if s.get("do", "visit") not in PLAN_DO: out.append(f"step {n}: do must be one of {'|'.join(PLAN_DO)}")
        if kinds[0] == "room" and s["room"] not in house.ROOMS: out.append(f"step {n}: room must be one of {'|'.join(house.ROOMS)}")
        elif kinds[0] == "object" and s["object"] not in objects: out.append(f"step {n}: unknown object {s['object']!r} (see house_info)")
        elif kinds[0] == "point":
            w, h = house.W, house.H; v = [s.get("x"), s.get("y")]
            if any(isinstance(c, bool) or not isinstance(c, (int, float)) or not math.isfinite(c) for c in v): out.append(f"step {n}: x and y must both be numbers (metres)")
            elif not (ROBOT_R <= v[0] <= w - ROBOT_R and ROBOT_R <= v[1] <= h - ROBOT_R): out.append(f"step {n}: ({v[0]}, {v[1]}) is outside the house")
    return out

def validate_humanoid_call(tool, args, stopped: bool, fallen: bool, posture: str = "standing") -> list:
    """-> list of error messages (empty = admissible). Same argument rules as orbit_ros.nao.toolspec.Arg.check."""
    spec = HUMANOID_TOOLS.get(tool)
    if spec is None: return [f"{tool!r} is not a humanoid tool"]
    if not isinstance(args, dict): return ["args must be an object"]
    out = []
    for name, a in spec.args.items():
        if name not in args:
            if a.required: out.append(f"{tool} needs {name}")
            continue
        msg = a.check(args[name])
        if msg: out.append(f"{tool}.{name} {msg}")
    if tool == "go_to":
        for k in ("x", "y"):
            v = args.get(k)
            if k in args and (isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v)): out.append(f"go_to.{k} must be a number (metres)")
    if tool == "set_led" and args.get("device") in ("Ears/Led/Left", "Ears/Led/Right"):
        value = args.get("value")
        if isinstance(value, int) and not isinstance(value, bool) and value > 255:
            out.append("set_led.value for an ear must be blue brightness 0..255")
    if tool in ("smooth_motion", "move_joints", "reach_point", "test_grasp",
                "transfer_chocolate_box", "lie_down", "recover_missing_boxes") and args.get("experimental") is not True:
        out.append(f"{tool}.experimental must be true")
    if tool == "reach_point":
        for key in ("x", "y", "z"):
            value = args.get(key)
            if key in args and (isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value)):
                out.append(f"reach_point.{key} must be a finite number in metres")
    if tool == "move_joints":
        targets, duration = args.get("targets"), args.get("duration_s")
        if not isinstance(targets, dict) or not targets:
            out.append("move_joints.targets must be a non-empty object")
        else:
            for name, value in targets.items():
                if name not in JOINT_NAMES: out.append(f"unknown joint {name!r}")
                if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                    out.append(f"target for {name!r} must be a finite number in radians")
        if isinstance(duration, bool) or not isinstance(duration, (int, float)) or not math.isfinite(duration) or not 1 <= duration <= 10:
            out.append("move_joints.duration_s must be a finite number from 1 to 10")
    if tool in ("plan_tasks", "run_plan") and "steps" in args: out += validate_plan_steps(args["steps"])
    if tool == "visit_tables":
        route = args.get("route")
        if (not isinstance(route, list) or not 1 <= len(route) <= 20
                or any(isinstance(n, bool) or not isinstance(n, int) or not 1 <= n <= len(house.TABLES) for n in route)):
            out.append(f"visit_tables.route must be a list of 1..20 table numbers from 1 to {len(house.TABLES)}")
    if "not_stopped" in spec.pre and stopped: out.append("robot is stopped (load_scene restarts it)")
    if "upright" in spec.pre and fallen: out.append("the robot has fallen: call stand_up first")
    elif "upright" in spec.pre and posture != "standing": out.append(f"the robot is {posture.replace('_', ' ')}: call stand_up first")
    return out

def _wrap(a): return (a + 180.0) % 360.0 - 180.0


def recovery_summary(table, missing_count, recovered, unconfirmed):
    """One-line result of recover_missing_boxes. A failed attempt names its reason and the table the box is measured on
    afterwards (fix log #145): live 15 Dec (plan_repair10) the box was set down in its home slot on table 1 but turned
    37 deg, the message said only "recovered: none", and the planner then moved table 2's own red box to table 3."""
    names = ", ".join(r["object"] for r in recovered if r["status"] == "ok") or "none"
    text = f"table {table}: {missing_count} box(es) missing; recovered: {names}"
    for r in recovered:
        if r["status"] != "ok":
            where = (r.get("measured_after") or [None])[0]
            text += (f"; {r['object']} not verified: {r.get('message')}; it is now measured "
                     + (f"on table {where}" if where is not None else "off every table"))
    if unconfirmed:
        text += f"; not recovered: {', '.join(u['object'] for u in unconfirmed)}"
    return text

# --------------------------------------------------------------------------------------------------------------- backends
class FakeNao:
    """Kinematic stand-in for the tests: a motion moves the robot by a fixed amount; it stops at contact with a wall or furniture of
    the house (a bump); it never falls unless `fall_on` says so. Not a model of the real NAO gait."""
    STEP = {"forward": (0.25, 0.0), "forward_long": (0.45, 0.0), "backward": (-0.15, 0.0), "side_left": (0.0, 0.10), "side_right": (0.0, -0.10),
            "forward_short": (0.04, 0.0), "backward_short": (-0.04, 0.0), "side_left_short": (0.0, 0.04), "side_right_short": (0.0, -0.04)}
    TURN = {"turn_left_20": 20, "turn_left_40": 40, "turn_left_60": 60, "turn_left_180": 180, "turn_right_20": -20, "turn_right_40": -40,
            "turn_right_60": -60}
    name = "fake"
    def __init__(self, extra_obstacles=()):
        self.x = self.y = self.yaw = 0.0; self.fallen = False; self.fall_on = set(); self.played = []; self.brush_mode = "off"
        self.leds = {}
        self.obstacles = house.obstacles() + list(extra_obstacles)
    def start(self, x, y, yaw): self.set_pose(x, y, yaw)
    def set_pose(self, x, y, yaw): self.x, self.y, self.yaw, self.fallen = float(x), float(y), float(yaw) % 360, False
    def set_brush_mode(self, mode): self.brush_mode = mode
    def pose(self): return self.x, self.y, self.yaw, self.fallen
    def _hits(self, x, y):
        r = 0.15                                                    # the NAO's real footprint is smaller than the guard's
        return any(abs(x - o["x"]) < o["sx"] / 2 + r and abs(y - o["y"]) < o["sy"] / 2 + r for o in self.obstacles)
    def play(self, motion):
        self.played.append(motion)
        if motion in self.fall_on: self.fallen = True; return
        if motion in self.TURN: self.yaw = (self.yaw + self.TURN[motion]) % 360; return
        if motion in self.STEP:
            f, l = self.STEP[motion]; c, s = math.cos(math.radians(self.yaw)), math.sin(math.radians(self.yaw))
            for k in range(1, 11):                                  # stop at the first contact, like a bump
                nx, ny = self.x + (f * c - l * s) * k / 10, self.y + (f * s + l * c) * k / 10
                if self._hits(nx, ny): return
            self.x, self.y = self.x + f * c - l * s, self.y + f * s + l * c
    def camera_png(self): return None
    def relax_arms(self, stopped=lambda: False):
        return {"status": "ok", "message": "no arm joints in the kinematic stand-in", "data": {"moved": False}}
    def play_routine(self, routine, stopped):
        """No joints here: a routine succeeds unless `fall_on` names it (then the robot is left fallen)."""
        self.played.append(routine.name)
        if routine.name in self.fall_on:
            self.fallen = True
            return {"status": "failed", "message": f"{routine.name}: the robot fell", "fell": True}
        return {"status": "ok", "message": f"{routine.name} complete", "data": {}}
    def set_led(self, device, value):
        self.leds[device] = value
        return True
    def get_led(self, device):
        return self.leds.get(device, 0) if device in LED_NAMES else None
    def brush_pos(self):
        c, s = math.cos(math.radians(self.yaw)), math.sin(math.radians(self.yaw)); return self.x + BRUSH_D * c, self.y + BRUSH_D * s

    def _sonar_field(self, lo, hi):
        best = None
        for a in range(lo, hi + 1, 5):
            c, s = math.cos(math.radians(self.yaw + a)), math.sin(math.radians(self.yaw + a))
            for k in range(1, 51):
                d = k * 0.05
                if best is not None and d >= best: break
                if any(abs(self.x + d * c - o["x"]) <= o["sx"] / 2 and abs(self.y + d * s - o["y"]) <= o["sy"] / 2 for o in self.obstacles):
                    best = d; break
        return best
    def sonar_sides(self):
        """Each chest sonar: distance to the nearest obstacle in its field (the NAO's: left -4 .. +56 deg from the heading,
        right mirrored; including obstacles the house map does not know), None beyond 2.5 m."""
        m, h = SONAR_MOUNT_YAW_DEG, SONAR_HALF_APERTURE_DEG
        return {"left": self._sonar_field(int(round(m - h)), int(round(m + h))),
                "right": self._sonar_field(int(round(-m - h)), int(round(-m + h)))}
    def sonar(self):
        """Distance to the nearest obstacle seen by either chest sonar, None beyond 2.5 m. (Until 2026-12-05 a single ray
        straight ahead: a box a few cm off the axis was found only by bumping; until 2026-12-08 one +-30 deg cone.)"""
        vals = [v for v in self.sonar_sides().values() if v is not None]
        return min(vals) if vals else None

class WebotsNao:
    """Webots NAO as an extern Supervisor controller (world webots/worlds/orbit_house.wbt)."""
    name = "webots"
    def __init__(self):
        from orbit_ros import ports
        ports.ensure_env()
        from .sim_select import ensure_webots_controller
        ensure_webots_controller()
        from controller import Supervisor                        # imported lazily: only available with Webots
        self.sup = Supervisor()
        self.dt = int(self.sup.getBasicTimeStep())
        self.node = self.sup.getSelf()
        self.t_field, self.r_field = self.node.getField("translation"), self.node.getField("rotation")
        self._refresh_brush()
        self.sonars = [d for d in (self.sup.getDevice("Sonar/Left"), self.sup.getDevice("Sonar/Right")) if d is not None]
        for d in self.sonars: d.enable(self.dt)
        self.fallbacks = 0                                       # motions that did not turn/move the robot as expected (counted only; never corrected by a supervisor move)
        self._last_motion_end = (None, -1.0)                     # (motion, simulated time) the last clip finished: lets a forward stride chain into the next
        self.cam = None
        self.floor_cam = None                                    # CameraBottom while navigating (vision-guided walking)
        self.motion_dir = find_motion_dir()
        self._motions = {}
        self._held_arm_joints = set()
        self._carry_monitor = None
        self.last_manipulation_contact = None                    # what the robot touched when manipulation last stopped
        self._overlay_cams = {}
        self._overlay_cameras_on()
    view_hook = None                 # display camera tracker (viewpoint.Viewpoint.track_update); display only
    _view_steps = 0

    _step_lock = threading.RLock()       # one thread steps Webots at a time (commands and the home dock's idle loop)

    def step(self, n=1):
        for _ in range(n):
            with self._step_lock:
                ended = self.sup.step(self.dt) == -1
            if ended: raise RuntimeError("Webots simulation ended")
            if getattr(self, "_ear_animation", False): self._animate_ears()
            # The deployed brush is carried by the robot: place it every step, not once per motion (it trailed behind a
            # stride or a turn, the robot walked over it, and then it jumped to the new pose).
            if getattr(self, "brush", None) is not None and self.brush_mode != "off": self._sync_brush()
            if getattr(self, "_overlay_cams", None):
                self._overlay_steps = getattr(self, "_overlay_steps", 0) + 1
                if self._overlay_steps % self.OVERLAY_LABEL_EVERY_STEPS == 0:
                    try: self._overlay_labels()
                    except Exception: self._overlay_cams = {}      # display only: never stop the robot for a label
            observer = getattr(self, "step_observer", None)
            if observer is not None:
                try: observer()                          # home dock: battery and docked state during commands
                except Exception: self.step_observer = None
            if self.view_hook is not None:
                self._view_steps += 1
                if self._view_steps % 4 == 0:            # viewpoint.TRACK_EVERY_STEPS
                    try: self.view_hook()
                    except Exception: self.view_hook = None   # a display problem must never stop the robot
    # --- ear-light animation while a command runs ---------------------------------------------------------------------
    EAR_ANIMATION_PERIOD = 1.2       # seconds per animation cycle
    def set_ear_animation(self, active):
        """Animate the ear LEDs every simulation step while `active` (a command is executing); stop when idle. The
        pattern follows what each ear LED supports: a hue cycle on an RGB LED, a cycle through the LED's own colours,
        or a chasing brightness pulse (left and right half a cycle apart) on a single-colour LED such as the NAO's blue
        ears. The caller restores the idle ear values afterwards."""
        self._ear_animation = bool(active)
        self._ear_frame = 0
    def _ear_modes(self):
        if getattr(self, "_ear_mode_cache", None) is None:
            modes = {}
            for name in ("Ears/Led/Left", "Ears/Led/Right"):
                led = self.sup.getDevice(name)
                node = self.sup.getFromDevice(led._tag) if led is not None else None
                colours = node.getField("color") if node is not None else None
                gradual = node.getField("gradual") if node is not None else None
                count = colours.getCount() if colours is not None else 1
                smooth = gradual.getSFBool() if gradual is not None else True
                modes[name] = (led, "rgb" if count == 0 else "cycle" if (count > 1 and not smooth) else "pulse", count)
            self._ear_mode_cache = modes
        return self._ear_mode_cache
    def _animate_ears(self):
        self._ear_frame += 1
        if self._ear_frame % 3:                      # every 3rd step (60 ms) is smooth enough
            return
        import colorsys
        t = self._ear_frame * self.dt / 1000.0 / self.EAR_ANIMATION_PERIOD
        for k, (led, mode, count) in enumerate(self._ear_modes().values()):
            if led is None:
                continue
            phase = (t + 0.5 * k) % 1.0
            if mode == "rgb":
                r, g, b = colorsys.hsv_to_rgb(phase, 1.0, 1.0)
                led.set((int(r * 255) << 16) | (int(g * 255) << 8) | int(b * 255))
            elif mode == "cycle":
                led.set(1 + int(phase * count) % count)
            else:
                led.set(int(40 + 215 * (0.5 - 0.5 * math.cos(2 * math.pi * phase))))
    def start(self, x, y, yaw):
        """The house is in the world file (webots/worlds/orbit_house.wbt); a new scene only puts the robot at its start."""
        self.set_pose(x, y, yaw)
    def set_pose(self, x, y, yaw):
        # Height: keep the robot's current height above the floor under it. NAO_Z is the origin height with the straight legs
        # of the world start; after any motion the NAO stands with bent knees ~2.8 cm lower, so placing it at NAO_Z dropped it
        # 2.8 cm. On the 3.6 mm station slab that drop pushed the soles through the slab, and the jammed feet could not turn
        # (live 2026-12-05: every turn after a scene reload on the dock turned 0 degrees). A fallen robot gets NAO_Z.
        cx, cy, cz = self.node.getPosition()
        up = self.node.getOrientation()[8]
        above = cz - house.floor_z(cx, cy)
        z_rel = above + 0.001 if up > 0.9 and 0.2 < above <= NAO_Z + 0.005 else NAO_Z
        self.t_field.setSFVec3f([float(x), float(y), z_rel + house.floor_z(x, y)])   # on the station deck: on its top
        self.r_field.setSFRotation([0.0, 0.0, 1.0, math.radians(yaw % 360)])
        self._sync_brush()
        self.node.resetPhysics(); self.step(10)

    def set_brush_mode(self, mode):
        if mode not in ("off", "vacuum", "mop"): raise ValueError(f"unknown cleaning brush mode {mode!r}")
        if mode == self.brush_mode:
            self._sync_brush()
            return
        self.brush_mode_field.setSFString(mode)
        self.step()
        self._refresh_brush()
        self._sync_brush()
        self.brush_mode = mode

    def _refresh_brush(self):
        self.brush = self.sup.getFromDef("NAO_CLEANING_BRUSH")
        if self.brush is None: raise RuntimeError("Webots house is missing DEF NAO_CLEANING_BRUSH")
        self.brush_mode_field = self.brush.getField("mode")
        if self.brush_mode_field is None: raise RuntimeError("Webots cleaning brush is missing its mode field")
        self.brush_mode = self.brush_mode_field.getSFString()

    def _sync_brush(self):
        if self.brush is None: return
        p = self.node.getPosition()
        r = self.node.getOrientation()
        yaw = math.atan2(r[3], r[0])
        if getattr(self, "_brush_fields", (None,))[0] is not self.brush:
            self._brush_fields = (self.brush, self.brush.getField("translation"), self.brush.getField("rotation"))
        _, t_field, r_field = self._brush_fields
        bx, by = p[0] + BRUSH_D * math.cos(yaw), p[1] + BRUSH_D * math.sin(yaw)
        t_field.setSFVec3f([bx, by, house.floor_z(bx, by) + 0.0005])
        r_field.setSFRotation([0.0, 0.0, 1.0, yaw])
    HUD_LINES, HUD_SHADOW_ID, HUD_MAX_CHARS = 6, 20, 90

    def show(self, lines):
        """Status text in the top-left of the Webots 3D view (Supervisor.setLabel): task, target, robot, route, obstacles. Display only."""
        for k in range(self.HUD_LINES):
            line = lines[k] if k < len(lines) else ""
            if len(line) > self.HUD_MAX_CHARS: line = line[:self.HUD_MAX_CHARS - 3] + "..."
            y = 0.01 + 0.032 * k
            # dark shadow first (labels HUD_SHADOW_ID+k), then the text: readable on white walls and on dark floors alike
            self.sup.setLabel(self.HUD_SHADOW_ID + k, line, 0.0115, y + 0.003, 0.04, 0x000000, 0.25, "Lucida Console")
            self.sup.setLabel(k, line, 0.01, y, 0.04, 0xFFFFFF, 0.0, "Lucida Console")

    def pose(self):
        p, R = self.node.getPosition(), self.node.getOrientation()
        self._sync_brush()
        return p[0], p[1], math.degrees(math.atan2(R[3], R[0])) % 360, R[8] < 0.5          # fallen when the body's z axis tilts > 60 deg
    def _load_motion(self, motion):
        """Parse a Webots .motion file: -> (list of Motor devices, [(time_ms, [angles])])."""
        spec = MOTIONS[motion]
        filename, scale, scaled = (spec, 1.0, "") if isinstance(spec, str) else spec
        with open(os.path.join(self.motion_dir, filename)) as f: lines = [l.strip() for l in f if l.strip()]
        motors = [self.sup.getDevice(n) for n in lines[0].split(",")[2:]]
        if any(m is None for m in motors): raise RuntimeError(f"motion {motion}: the NAO has no motor for one of its joints")
        previous = [None] * len(motors); rows = []
        for l in lines[1:]:
            p = l.split(","); mi, sec, ms = p[0].split(":")          # MM:SS:mmm
            fields = p[2:]
            if len(fields) != len(motors): raise RuntimeError(f"motion {motion}: expected {len(motors)} joint angles, got {len(fields)}")
            angles = []
            for i, value in enumerate(fields):
                if value == "*":
                    if previous[i] is None: raise RuntimeError(f"motion {motion}: joint {i} repeats an angle before defining one")
                    angles.append(previous[i])
                else:
                    previous[i] = float(value)
                    angles.append(previous[i])
            rows.append((int(mi) * 60000 + int(sec) * 1000 + int(ms), angles))
        if scale != 1.0:
            names = lines[0].split(",")[2:]
            keep = [scaled == "all" or (n.endswith("Pitch") and not n.endswith("HipYawPitch")) for n in names]
            base = rows[0][1]
            rows = [(t, [b + (a - b) * scale if k else a for a, b, k in zip(angles, base, keep)]) for t, angles in rows]
        return motors, rows

    def _trajectory(self, motors, frames, stopped, max_delta=None, allow_contact_stop=False, monitor=None):
        sensors = []
        for motor in motors:
            sensor = motor.getPositionSensor()
            if sensor is None:
                raise ValueError(f"{motor.getName()} has no position sensor")
            sensor.enable(self.dt)
            sensors.append(sensor)
        self.step()
        start = [sensor.getValue() for sensor in sensors]
        if not all(math.isfinite(value) for value in start):
            raise ValueError("joint position sensors did not return finite values")
        def stop_trajectory(status, message):
            invalid = []
            for motor, sensor in zip(motors, sensors):
                value = sensor.getValue()
                if math.isfinite(value):
                    set_motor_position(motor, value)
                else:
                    invalid.append(motor.getName())
            self.step()
            if invalid:
                return {"status": "failed", "message": f"cannot hold joints with invalid sensor readings: {', '.join(invalid)}"}
            return {"status": status, "message": message}

        # a target that sits on a limit may come back a rounding error outside it (interpolated or measured values)
        frames = [(duration, [min(motor.getMaxPosition(), max(motor.getMinPosition(), target))
                              if math.isfinite(target) and motor.getMinPosition() - 1e-6 <= target <= motor.getMaxPosition() + 1e-6
                              else target for motor, target in zip(motors, targets)])
                  for duration, targets in frames]
        previous = start
        for duration, targets in frames:
            for motor, current, target in zip(motors, previous, targets):
                if not math.isfinite(target) or not motor.getMinPosition() <= target <= motor.getMaxPosition():
                    raise ValueError(f"{motor.getName()} target {target} is outside its motor limits")
                if max_delta is not None and abs(target - current) > max_delta:
                    raise ValueError(f"{motor.getName()} change exceeds {max_delta} radians")
                if 1.875 * abs(target - current) > motor.getMaxVelocity() * duration:
                    raise ValueError(f"{motor.getName()} trajectory exceeds its maximum velocity")
            previous = targets
        previous = start
        for duration, targets in frames:
            ticks = max(1, math.ceil(duration * 1000 / self.dt))
            for tick in range(1, ticks + 1):
                if stopped():
                    return stop_trajectory("cancelled", "trajectory stopped: cancellation requested")
                if self.node.getOrientation()[8] < 0.5:
                    return stop_trajectory("failed", "trajectory stopped: robot fallen")
                reason = monitor() if monitor is not None else None
                if reason:
                    return stop_trajectory("failed", reason)
                u = tick / ticks
                blend = u * u * u * (10 + u * (-15 + 6 * u))
                for motor, a, b in zip(motors, previous, targets):
                    set_motor_position(motor, a + (b - a) * blend)
                self.step()
            previous = targets
        for _ in range(max(1, math.ceil(0.5 * 1000 / self.dt))):
            if stopped():
                return stop_trajectory("cancelled", "trajectory stopped: cancellation requested")
            if self.node.getOrientation()[8] < 0.5:
                return stop_trajectory("failed", "trajectory stopped: robot fallen")
            reason = monitor() if monitor is not None else None
            if reason:
                return stop_trajectory("failed", reason)
            self.step()
        reason = monitor() if monitor is not None else None
        if reason:
            return stop_trajectory("failed", reason)
        measured = [sensor.getValue() for sensor in sensors]
        if not all(math.isfinite(value) for value in measured):
            return {"status": "failed", "message": "joint position sensors returned invalid measurements"}
        errors = [abs(a - b) for a, b in zip(measured, previous)]
        if self.node.getOrientation()[8] < 0.5 or (not allow_contact_stop and max(errors, default=0) > 0.08):
            for motor, value in zip(motors, measured):
                set_motor_position(motor, value)
            self.step()
            worst = max(range(len(errors)), key=errors.__getitem__) if errors else None
            return {"status": "failed", "message": "trajectory did not reach its targets or the robot fell",
                    "data": {"max_error_rad": max(errors, default=0),
                             "worst_joint": motors[worst].getName() if worst is not None else None,
                             "worst_joint_target_rad": round(previous[worst], 3) if worst is not None else None,
                             "worst_joint_measured_rad": round(measured[worst], 3) if worst is not None else None}}
        return {"status": "ok", "message": "joint trajectory completed",
                "data": {"max_error_rad": max(errors, default=0)}}

    def move_joints(self, targets, duration, stopped, allow_contact_stop=False, monitor=None):
        motors = []
        for name in targets:
            motor = self.sup.getDevice(name)
            if motor is None: raise ValueError(f"joint {name!r} is unavailable")
            motors.append(motor)
        return self._trajectory(motors, [(duration, list(targets.values()))], stopped, max_delta=0.35,
                                allow_contact_stop=allow_contact_stop, monitor=monitor)

    ARM_REST_TOLERANCE = 0.25        # rad: an arm further than this from the relaxed pose is brought down before walking

    def arms_off_rest(self):
        """Arm joints (not held by a carry) further than ARM_REST_TOLERANCE from the relaxed pose (motion_library.ARMS_DOWN)."""
        from .motion_library import ARMS_DOWN
        off = {}
        for name, rest in ARMS_DOWN.items():
            if name in self._held_arm_joints: continue
            motor = self.sup.getDevice(name)
            sensor = motor.getPositionSensor() if motor is not None else None
            if sensor is None: continue
            if sensor.getSamplingPeriod() <= 0:
                sensor.enable(self.dt); self.step()
            value = sensor.getValue()
            if math.isfinite(value) and abs(value - rest) > self.ARM_REST_TOLERANCE: off[name] = value
        return off

    def relax_arms(self, stopped=lambda: False):
        """Bring the arms not held by a carry down to the relaxed standing pose (motion_library.ARMS_DOWN: hanging at the
        sides, elbows slightly bent, palms in) with a smooth guarded joint trajectory (motor limits, velocity limit, at most
        0.33 rad per segment, fall check). The NAO model starts with its arms straight forward (every joint at zero) and the
        walking clips drive only the legs, so without this the arms stayed stretched out in front."""
        from .motion_library import ARMS_DOWN
        if not self.arms_off_rest():
            return {"status": "ok", "message": "arms already relaxed", "data": {"moved": False}}
        names = [n for n in ARMS_DOWN if n not in self._held_arm_joints and self.sup.getDevice(n) is not None]
        motors = [self.sup.getDevice(n) for n in names]
        for m in motors:
            s = m.getPositionSensor()
            if s.getSamplingPeriod() <= 0: s.enable(self.dt)
        self.step()
        start = [m.getPositionSensor().getValue() for m in motors]
        goal = [ARMS_DOWN[n] for n in names]
        n_seg = max(1, math.ceil(max(abs(b - a) for a, b in zip(start, goal)) / 0.33))
        frames = [(0.35, [a + (b - a) * k / n_seg for a, b in zip(start, goal)]) for k in range(1, n_seg + 1)]
        result = self._trajectory(motors, frames, stopped, max_delta=0.35)
        result.setdefault("data", {})["moved"] = True
        return result

    def hold_right_arm(self):
        """Keep the right arm and fingers where they are while walking motions play (the gait leaves them alone)."""
        self.begin_carry()

    def begin_carry(self):
        self._held_arm_joints = {
            "RShoulderPitch", "RShoulderRoll", "RElbowYaw", "RElbowRoll", "RWristYaw",
            *(f"RPhalanx{i}" for i in range(1, 9)),
        }

    def end_carry(self):
        self._held_arm_joints.clear()
        self._carry_monitor = None

    def joint_positions(self):
        devices = []
        for name in JOINT_NAMES:
            motor = self.sup.getDevice(name)
            if motor is None: raise ValueError(f"joint {name!r} is unavailable")
            sensor = motor.getPositionSensor()
            if sensor is None: raise ValueError(f"joint {name!r} has no position sensor")
            sensor.enable(self.dt)
            devices.append((name, motor, sensor))
        self.step()
        positions = {}
        for name, motor, sensor in devices:
            value = sensor.getValue()
            if not math.isfinite(value): raise ValueError(f"joint {name!r} returned an invalid position")
            positions[name] = {"position_rad": value, "min_rad": motor.getMinPosition(),
                               "max_rad": motor.getMaxPosition()}
        return positions

    def _right_grasp_center(self):
        motor = self.sup.getDevice("RWristYaw")
        motor_node = self.sup.getFromDevice(motor._tag) if motor else None
        joint = motor_node.getParentNode() if motor_node else None
        field = joint.getField("endPoint") if joint else None
        wrist = field.getSFNode() if field else None
        if wrist is None:
            raise ValueError("cannot inspect the right wrist pose")
        position, rotation = wrist.getPosition(), wrist.getOrientation()
        local = (0.067, 0.0, -0.015)
        center = [position[i] + sum(rotation[3 * i + j] * local[j] for j in range(3)) for i in range(3)]
        if not all(math.isfinite(value) for value in center):
            raise ValueError("right wrist pose is invalid")
        return center

    READY_HAND = (0.12, -0.10, 0.17)            # robot frame: hand raised in front of the chest, above any tabletop

    def _local_to_world(self, local):
        origin, rotation = self.node.getPosition(), self.node.getOrientation()
        if not all(math.isfinite(v) for v in (*origin, *rotation, *local)):
            raise ValueError("robot pose is invalid")
        return [origin[i] + sum(rotation[3 * i + j] * local[j] for j in range(3)) for i in range(3)]

    def _solve_high_wrist(self, local, arm_seed=None):
        from .reach_kinematics import ARM_JOINTS, solve_grasp_center_high_wrist
        positions = self.joint_positions()
        limits = [(positions[name]["min_rad"], positions[name]["max_rad"]) for name in ARM_JOINTS]
        seeds = ([list(arm_seed)] if arm_seed is not None else []) + [
            [1.4, 0.0, 0.0, 0.5, 0.0], [1.4, 0.0, 0.0, 0.0, 0.0], [1.4, -0.2, 1.3, 0.5, 0.0]]
        try:
            return solve_grasp_center_high_wrist(tuple(local), limits, extra_seeds=seeds)
        except ValueError:
            return None

    def arm_angles(self):
        from .reach_kinematics import ARM_JOINTS
        positions = self.joint_positions()
        return {name: positions[name]["position_rad"] for name in ARM_JOINTS}

    def lower_arm(self, angles, stopped, monitor=None):
        """Return the right arm to the given joint angles (e.g. the hanging pose saved before a transfer), in steps."""
        current = self.arm_angles()
        count = max(1, math.ceil(max(abs(angles[name] - current[name]) for name in angles) / 0.3))
        for step in range(1, count + 1):
            targets = {name: current[name] + (angles[name] - current[name]) * step / count for name in angles}
            result = self.move_joints(targets, 1.5, stopped, monitor=monitor)
            if result["status"] != "ok":
                return result
        return {"status": "ok", "message": "right arm lowered"}

    def reach_tabletop_point(self, target, stopped, monitor=None, arm_seed=None, from_above=True):
        """Reach a point on a tabletop in front of the robot, from the raised ready pose, without sweeping the hand into
        the table: either lower it straight down over the target (placing a held box), or lower it just above the tabletop
        a few centimetres nearer the robot than the target and slide forward (grasping: the palm must not land on the low
        box's top, and the fingers close around its sides)."""
        origin, rotation = self.node.getPosition(), self.node.getOrientation()
        if not all(math.isfinite(v) for v in (*origin, *rotation, *target)):
            return {"status": "failed", "message": "robot pose or reach target is invalid"}
        rel = [sum(rotation[3 * i + j] * (target[i] - origin[i]) for i in range(3)) for j in range(3)]

        def first_solvable(points):
            for local in points:
                solution = self._solve_high_wrist(local, arm_seed)
                if solution is not None:
                    return local, solution
            return None

        if from_above:
            vias = [first_solvable([(rel[0], rel[1], rel[2] + dz) for dz in (0.06, 0.08, 0.04)])]
        else:
            # over the table (its front edge is ~8 cm nearer than the box centre), then down to just above the top
            slide = [dx for dx in (0.05, 0.04, 0.03, 0.02) if rel[0] - dx >= 0.14] or [0.0]
            vias = [first_solvable([(rel[0] - dx, rel[1], rel[2] + 0.06) for dx in slide]),
                    first_solvable([(rel[0] - dx, rel[1], rel[2] + 0.012) for dx in slide])]
        for via in vias:
            if via is None:
                return {"status": "rejected", "message": "no safe arm path over the tabletop to the target"}
            result = self.reach_point(self._local_to_world(via[0]), stopped, monitor=monitor, arm_seed=via[1])
            if result["status"] != "ok":
                return result
        high_wrist = self._solve_high_wrist(rel, arm_seed)    # keep the palm above the tabletop at the target too
        return self.reach_point(target, stopped, monitor=monitor,
                                arm_seed=high_wrist if high_wrist is not None else arm_seed)

    def reach_point(self, target, stopped, monitor=None, arm_seed=None):
        from .reach_kinematics import ARM_JOINTS, grasp_center, solve_grasp_center

        positions = self.joint_positions()
        current = [positions[name]["position_rad"] for name in ARM_JOINTS]
        limits = [(positions[name]["min_rad"], positions[name]["max_rad"]) for name in ARM_JOINTS]
        origin, rotation = self.node.getPosition(), self.node.getOrientation()
        measured = self._right_grasp_center()
        if not all(math.isfinite(v) for v in (*origin, *rotation)):
            return {"status": "failed", "message": "robot pose is invalid"}

        def world_from_local(local):
            return [origin[i] + sum(rotation[3 * i + j] * local[j] for j in range(3)) for i in range(3)]

        predicted = world_from_local(grasp_center(current))
        if math.dist(predicted, measured) > 0.015:
            return {"status": "rejected", "message": "the arm model does not match the measured wrist pose",
                    "data": {"model_error_m": math.dist(predicted, measured)}}
        relative = [sum(rotation[3 * i + j] * (target[i] - origin[i]) for i in range(3)) for j in range(3)]
        seeds = ([arm_seed] if arm_seed is not None else []) + [
            current, [1.4, 0.0, 0.0, 0.0, 0.0], [1.4, -0.2, 1.3, 0.5, 0.0]]
        solution = None
        for seed in seeds:
            solution = solve_grasp_center(relative, seed, limits)
            if solution is not None:
                break
        if solution is None:
            seed_error = math.dist(grasp_center(arm_seed), relative) if arm_seed is not None else None
            return {"status": "rejected", "message": "target is outside the supported right-arm reach",
                    "data": {"target_robot_frame_m": [round(v, 4) for v in relative],
                             "planned_seed_error_m": round(seed_error, 4) if seed_error is not None else None}}
        count = max(1, math.ceil(max(abs(a - b) for a, b in zip(current, solution)) / 0.3))
        for step in range(1, count + 1):
            targets = {name: a + (b - a) * step / count for name, a, b in zip(ARM_JOINTS, current, solution)}
            result = self.move_joints(targets, 2.0, stopped, monitor=monitor) if monitor is not None else self.move_joints(targets, 2.0, stopped)
            if result["status"] != "ok":
                return result
            actual = self.joint_positions()
            reason = monitor() if monitor is not None else None
            if reason:
                for name in ARM_JOINTS:
                    set_motor_position(self.sup.getDevice(name), actual[name]["position_rad"])
                return {"status": "failed", "message": reason}
            origin, rotation = self.node.getPosition(), self.node.getOrientation()
            predicted = world_from_local(grasp_center([actual[name]["position_rad"] for name in ARM_JOINTS]))
            measured = self._right_grasp_center()
            if not all(math.isfinite(v) for v in (*origin, *rotation)) or math.dist(predicted, measured) > 0.015:
                return {"status": "failed", "message": "the arm model diverged from the measured wrist pose"}
        error = math.dist(measured, target)
        if error > 0.02:
            return {"status": "failed", "message": "the measured hand did not reach the target",
                    "data": {"target": list(target), "hand": measured, "error_m": error}}
        return {"status": "ok", "message": "the measured right hand reached the point; no grasp was attempted",
                "data": {"target": list(target), "hand": measured, "error_m": error}}

    def protect_object(self, name):
        if name != "TV remote":
            raise ValueError(f"object protection is not supported for {name!r}")
        children = self.sup.getRoot().getField("children")
        matches = []
        for i in range(children.getCount()):
            node = children.getMFNode(i)
            field = node.getField("name")
            if field and field.getSFString() == "TV_remote_3":
                matches.append(node)
        if len(matches) != 1:
            raise ValueError("the scene must contain exactly one TV_remote_3")
        node = matches[0]
        physics = node.getField("physics")
        bounding = node.getField("boundingObject")
        if not physics or physics.getSFNode() is None or not bounding or bounding.getSFNode() is None:
            raise ValueError("the TV remote needs collision geometry and physics; reload the updated world")
        initial = node.getPosition()
        if not all(math.isfinite(value) for value in initial):
            raise ValueError("the TV remote position is invalid")

        def monitor():
            position = node.getPosition()
            if not all(math.isfinite(value) for value in position):
                return "protected object position became invalid"
            if math.dist(initial, position) > 0.005:
                return "protected TV remote moved more than 0.005 m; approach stopped"
            points = [p.point for p in node.getContactPoints()]
            if any(math.dist(contact.point, point) < 0.003
                   for contact in self.node.getContactPoints(True) for point in points):
                return "robot contacted the protected TV remote; approach stopped"
            return None

        return monitor

    def _finger_node_ids(self, fingers):
        ids = {}
        for name in fingers:
            motor = self.sup.getDevice(name)
            device = self.sup.getFromDevice(motor._tag) if motor else None
            joint = device.getParentNode() if device else None
            field = joint.getField("endPoint") if joint else None
            endpoint = field.getSFNode() if field else None
            if endpoint is None: raise ValueError(f"cannot inspect the contact node for {name}")
            ids[endpoint.getId()] = name
        if len(ids) != len(fingers): raise ValueError("finger contact nodes are not distinct")
        return ids

    def _grasp_contacts(self, prop, finger_ids):
        prop_points = [point.point for point in prop.getContactPoints()]
        names = set()
        for contact in self.node.getContactPoints(True):
            name = finger_ids.get(contact.node_id)
            if name and any(
                    math.dist(contact.point, point) < 0.003 for point in prop_points):
                names.add(name)
        return sorted(names)

    @staticmethod
    def _box_center(node):
        position, rotation = node.getPosition(), node.getOrientation()
        if not all(math.isfinite(v) for v in (*position, *rotation)):
            raise ValueError("chocolate box pose is invalid")
        return [position[i] + rotation[3 * i + 2] * house.CHOCOLATE_BOX_HEIGHT / 2 for i in range(3)]

    def _robot_part_name(self, node_id):
        node = self.sup.getFromId(node_id)
        if node is None:
            return f"node {node_id}"
        names = []
        for _ in range(8):                                    # generic Solid names ("solid") say nothing: name the owning link
            field = node.getField("name")
            name = (field.getSFString() if field else "") or node.getDef() or ""
            if name and name not in names:
                names.append(name)
            if name and name.lower() not in ("solid", "nao"):
                break
            parent = node.getParentNode()
            if parent is None or parent.getId() == self.node.getId():
                break
            node = parent
        return " in ".join(names) or f"node {node_id}"

    def _manipulation_collision(self, target_box, protected_nodes, phase=None):
        robot_contacts = self.node.getContactPoints(True)
        if not all(math.isfinite(v) for contact in robot_contacts for v in contact.point):
            return "robot contact data became invalid during manipulation"
        target_id = target_box.getId()
        for name, node in protected_nodes:
            if node.getId() == target_id:
                continue
            points = [contact.point for contact in node.getContactPoints()]
            if not all(math.isfinite(v) for point in points for v in point):
                return f"contact data for {name} became invalid during manipulation"
            hit = next((contact for contact in robot_contacts for point in points
                        if contact.point[2] > 0.08 and math.dist(contact.point, point) < 0.003), None)
            if hit is not None:
                part = self._robot_part_name(hit.node_id)
                self.last_manipulation_contact = {
                    "object": name, "robot_part": part, "phase": phase,
                    "point": [round(v, 4) for v in hit.point]}
                return (f"the robot contacted {name} during box manipulation "
                        f"({part}{f', {phase} phase' if phase else ''}, z={hit.point[2]:.3f} m)")
        return None

    def _box_supported_by(self, box, table):
        """True when the box rests on the table. Shared contact points prove it directly; but Webots stops reporting
        contacts once a resting body falls asleep (physicsDisableTime, 1 s by default), and placing is followed by several
        seconds of arm retraction (live, 2026-12-04: a box placed 1 mm from its slot was reported unverified). A sleeping box
        counts as supported when the Supervisor measures it still, upright and with its centre within 4 mm of the resting
        height on a tabletop; the caller separately requires it inside the table's bounds and released by the hand."""
        box_points = [contact.point for contact in box.getContactPoints()]
        table_points = [contact.point for contact in table.getContactPoints()]
        if not all(math.isfinite(v) for point in (*box_points, *table_points) for v in point):
            return False
        if any(math.dist(a, b) < 0.005 for a in box_points for b in table_points):
            return True
        try:
            # the box node's origin is its bottom face: compare the geometric centre (as the caller's height check does)
            center, rotation, velocity = self._box_center(box), box.getOrientation(), box.getVelocity()
        except Exception:
            return False
        if not all(math.isfinite(v) for v in (*center, *rotation, *velocity)):
            return False
        return (abs(center[2] - house.CHOCOLATE_BOX_CENTER_Z) <= 0.004 and rotation[8] >= 0.99
                and math.hypot(*velocity[:3]) <= 0.01)

    # sideways pinch + connector lock ---------------------------------------------------------------------------------
    PINCH_LIFT_PITCH = 0.35     # shoulder pitch taken off the grasp pose to raise the hand ~8 cm above the box
    THUMB_DURING_DESCENT = 0.5  # the open thumb sticks ~3.5 cm out on the palm side and would hit the box on the way down
    # test_grasp holds the prop by finger friction alone (no connector). The closure stops at the first opposing contacts,
    # when the finger motors are commanded only 0.1 rad past the contact; live (7 Dec) the prop then slipped out during the
    # lift or stayed on its stand in 5 of 8 attempts. After contact the fingers are commanded this much further closed
    # (motor force rises with the position error) and the lift is slower. 0.0 restores the old behaviour (A/B test).
    GRASP_TEST_SQUEEZE_RAD = 0.3
    GRASP_TEST_LIFT_S = 3.0

    def hand_connector(self):
        """The active connector in the right hand slot (see house.HAND_CONNECTOR)."""
        device = self.sup.getDevice(house.HAND_CONNECTOR)
        if device is None:
            raise ValueError("the right hand has no connector: regenerate the world with tools/make_house_world.py")
        if not getattr(self, "_connector_presence_on", False):
            device.enablePresence(self.dt)
            self._connector_presence_on = True
            self.step()
        return device

    def _arm_limits(self):
        from .reach_kinematics import ARM_JOINTS
        positions = self.joint_positions()
        return [(positions[name]["min_rad"], positions[name]["max_rad"]) for name in ARM_JOINTS]

    def _robot_relative(self, point):
        origin, rotation = self.node.getPosition(), self.node.getOrientation()
        if not all(math.isfinite(v) for v in (*origin, *rotation, *point)):
            raise ValueError("robot pose or target is invalid")
        return [sum(rotation[3 * i + j] * (point[i] - origin[i]) for i in range(3)) for j in range(3)]

    def move_arm_to(self, angles, stopped, monitor=None, duration=0.8, allow_contact_stop=False):
        """Move the five right-arm joints to `angles` in increments of at most 0.3 rad."""
        from .reach_kinematics import ARM_JOINTS
        # Each increment is planned from the measured arm, not the previous target: an arm lagging its targets
        # (gravity, a held box) would otherwise make the next increment exceed move_joints' 0.35 rad step limit.
        for _ in range(12):
            current = self.arm_angles()
            gap = max(abs(a - current[name]) for name, a in zip(ARM_JOINTS, angles))
            if gap < 1e-3:
                break
            scale = min(1.0, 0.3 / gap)
            targets = {name: current[name] + (a - current[name]) * scale for name, a in zip(ARM_JOINTS, angles)}
            result = self.move_joints(targets, duration, stopped, allow_contact_stop=allow_contact_stop, monitor=monitor)
            if result["status"] != "ok":
                return result
            if scale == 1.0:
                break
        # Report an arm that did not get there (live: blocked by a table edge, it stayed 2 rad short and this used to
        # return ok, so callers believed the hand was raised).
        current = self.arm_angles()
        gap = max(abs(a - current[name]) for name, a in zip(ARM_JOINTS, angles))
        if gap > self.ARM_REACH_TOLERANCE:
            return {"status": "failed", "message": f"the right arm stopped {gap:.2f} rad short of its target (blocked?)",
                    "data": {"arm_rad": {k: round(v, 3) for k, v in current.items()}}}
        return {"status": "ok"}

    ARM_REACH_TOLERANCE = 0.1     # rad: an arm move ending further than this from its target is reported as failed

    def _move_fingers(self, names, target, stopped, monitor=None):
        for _ in range(10):
            positions = self.joint_positions()
            targets = {n: (min(target, positions[n]["position_rad"] + 0.25) if target > positions[n]["position_rad"]
                           else max(target, positions[n]["position_rad"] - 0.3)) for n in names}
            if all(abs(targets[n] - positions[n]["position_rad"]) < 0.015 for n in names):
                return {"status": "ok"}
            result = self.move_joints(targets, 0.6, stopped, monitor=monitor)
            if result["status"] != "ok":
                return result
        return {"status": "failed", "message": "right fingers did not reach the requested position"}

    def raise_hand_ready(self, stopped, monitor=None):
        """Hold the right arm forward above tabletop height in the sideways-pinch orientation (palm facing left), fingers
        open and the thumb half closed. Done away from the table: the swing up from the hanging arm passes low in front."""
        from .reach_kinematics import PINCH_NOMINAL
        fingers = [f"RPhalanx{i}" for i in range(1, 9)]
        result = self._move_fingers(fingers, 1.0, stopped, monitor)
        if result["status"] != "ok":
            return result
        result = self._move_fingers(("RPhalanx7", "RPhalanx8"), self.THUMB_DURING_DESCENT, stopped, monitor)
        if result["status"] != "ok":
            return result
        ready = list(PINCH_NOMINAL)
        ready[0] -= self.PINCH_LIFT_PITCH + 0.1
        result = self.move_arm_to(ready, stopped, monitor=monitor, duration=1.0)
        return {**result, "message": "right hand raised, ready to pinch"} if result["status"] == "ok" else result

    def grasp_chocolate_box(self, record, hand_target, protected_nodes, stopped, arm_seed=None):
        """Lower the open hand beside the box in the sideways pinch, close the fingers until they hold it from both sides,
        lock the hand connector onto the box and lift it."""
        import numpy as np
        from .reach_kinematics import ARM_JOINTS, hand_frame, solve_pinch
        box = record["node"]
        fingers = [f"RPhalanx{i}" for i in range(1, 9)]
        finger_ids = self._finger_node_ids(fingers)
        wrist_motor = self.sup.getDevice("RWristYaw")
        wrist_device = self.sup.getFromDevice(wrist_motor._tag) if wrist_motor else None
        wrist_joint = wrist_device.getParentNode() if wrist_device else None
        wrist_field = wrist_joint.getField("endPoint") if wrist_joint else None
        wrist = wrist_field.getSFNode() if wrist_field else None
        if wrist is None:
            return {"status": "rejected", "message": "cannot inspect the right palm contact node"}
        wrist_id = wrist.getId()
        try:
            connector = self.hand_connector()
            initial = self._box_center(box)
            from .table_manipulation import GRASP_HEIGHT_OFFSET
            rel = self._robot_relative([initial[0], initial[1], initial[2] + GRASP_HEIGHT_OFFSET])
            limits = self._arm_limits()
        except ValueError as exc:
            return {"status": "failed", "message": str(exc)}
        grasp = solve_pinch(rel, limits)
        if grasp is None:
            return {"status": "rejected", "message": "the box is outside the right hand's pinch reach from here",
                    "data": {"box_robot_frame_m": [round(v, 3) for v in rel]}}
        above = list(grasp)
        above[0] -= self.PINCH_LIFT_PITCH
        phase = {"name": "approach"}

        def watch():
            if stopped():
                return "chocolate-box transfer cancelled at a safe motion boundary"
            if self.node.getOrientation()[8] < 0.5:
                return "the robot fell during chocolate-box manipulation"
            try:
                center = self._box_center(box)
            except ValueError:
                return "chocolate box pose became invalid"
            contacts = self.node.getContactPoints(True)
            box_points = [point.point for point in box.getContactPoints()]
            if not all(math.isfinite(v) for point in box_points for v in point):
                return "chocolate-box contact data became invalid"
            matching = [contact for contact in contacts if any(
                math.dist(contact.point, point) < 0.003 for point in box_points)]
            offending = [contact for contact in matching if contact.node_id not in finger_ids and
                         not (phase["name"] in ("close", "lift", "carry") and contact.node_id == wrist_id)]
            if offending and phase["name"] in ("approach", "close"):
                contact = offending[0]
                part = self._robot_part_name(contact.node_id)
                self.last_manipulation_contact = {"object": "chocolate box", "robot_part": part, "phase": phase["name"],
                                                  "point": [round(v, 4) for v in contact.point]}
                return (f"a non-finger robot part contacted the chocolate box ({part}, {phase['name']} phase, "
                        f"z={contact.point[2]:.3f} m)")
            collision = self._manipulation_collision(box, protected_nodes, phase["name"])
            if collision:
                return collision
            if phase["name"] == "approach" and math.dist(initial, center) > 0.015:
                return "the hand pushed the chocolate box while lowering beside it"
            if phase["name"] == "close" and math.dist(initial, center) > 0.04:      # under half the 9 cm slot pitch
                return f"the chocolate box slid {math.dist(initial, center):.3f} m away while the fingers closed"
            if phase["name"] in ("lift", "carry"):
                if not connector.isLocked():
                    return "the hand connector released the chocolate box"
                if math.dist(connector_node.getPosition(), center) > house.CONNECTOR_DISTANCE + 0.01:
                    return "the chocolate box shifted away from the right hand"
            return None

        connector_node = self.sup.getFromDevice(connector._tag)
        # Diagnostics of this grasp (fix log #104): hand and box poses at each phase, their offset in the robot frame
        # and in the hand's own frame, finger contacts per side at every closing step. Kept even when the grasp fails
        # part-way (self.last_grasp_diag is read by the session after the call). Observation only.
        diag = {"phases": {}, "close_steps": []}
        self.last_grasp_diag = diag

        def snap(label):
            try:
                diag["phases"][label] = self._grasp_snapshot(box, connector_node, finger_ids)
            except Exception as exc:                    # diagnostics never break the grasp
                diag["phases"][label] = {"error": f"{type(exc).__name__}: {exc}"[:120]}

        snap("start")
        if connector.isLocked():
            connector.unlock()
        result = self.move_arm_to(above, stopped, monitor=watch)
        if result["status"] != "ok":
            return result
        for step in range(1, 8):                    # straight down beside the box
            result = self.move_arm_to([a + (b - a) * step / 7 for a, b in zip(above, grasp)], stopped, monitor=watch,
                                      allow_contact_stop=True)
            if result["status"] != "ok":
                return result
        phase["name"] = "close"
        snap("after_approach")
        after_approach = self._robot_relative(self._box_center(box))      # diagnostics: which phase moved the box
        contacts = []
        for target_angle in (0.9, 0.8, 0.7, 0.6, 0.5, 0.4, 0.3, 0.2, 0.1, 0.0):
            positions = self.joint_positions()
            targets = {name: min(positions[name]["position_rad"], max(target_angle, positions[name]["position_rad"] - 0.1))
                       for name in fingers}
            result = self.move_joints(targets, 0.8, stopped, allow_contact_stop=True, monitor=watch)
            if result["status"] != "ok":
                return result
            contacts = self._grasp_contacts(box, finger_ids)
            diag["close_steps"].append({"finger_target_rad": target_angle, **self._contact_sides(contacts)})
            if self._opposing_grasp_contacts(contacts):
                break
        snap("after_close")
        if not self._opposing_grasp_contacts(contacts):
            hand = connector_node.getPosition(); box_now = self._box_center(box)
            here = self._robot_relative(box_now), self._robot_relative(hand)
            return {"status": "failed", "message": "opposing finger contacts with the chocolate box were not detected",
                    "data": {"finger_contacts": contacts,
                             "box_target_robot_frame_m": [round(v, 3) for v in (rel[0], rel[1], rel[2] - GRASP_HEIGHT_OFFSET)],
                             "box_after_approach_robot_frame_m": [round(v, 3) for v in after_approach],
                             "box_in_robot_frame_m": [round(v, 3) for v in here[0]],
                             "hand_in_robot_frame_m": [round(v, 3) for v in here[1]],
                             "arm_rad": {k: round(v, 3) for k, v in self.arm_angles().items()}}}
        if not connector.getPresence():
            return {"status": "failed", "message": "the fingers hold the box but the hand connector does not reach it",
                    "data": {"finger_contacts": contacts}}
        connector.lock()
        self.step(2)
        if not connector.isLocked():
            return {"status": "failed", "message": "the hand connector did not lock onto the chocolate box"}
        try:
            held_rel = self._robot_relative(self._box_center(box))
        except ValueError as exc:
            return {"status": "failed", "message": str(exc)}
        angles = self.arm_angles()
        g, axis, palm = hand_frame(tuple(angles[name] for name in ARM_JOINTS))
        basis = np.column_stack((axis, palm, np.cross(axis, palm)))
        self.held_box_coeffs = tuple(np.linalg.solve(basis, np.asarray(held_rel) - g).tolist())

        phase["name"] = "lift"
        self.begin_carry()
        carry_monitor = watch
        self._carry_monitor = carry_monitor
        for step in range(1, 6):
            result = self.move_arm_to([a + (b - a) * step / 5 for a, b in zip(grasp, above)], stopped, monitor=watch)
            if result["status"] != "ok":
                return {**result, "_carry_monitor": carry_monitor}
        try:
            lift = self._box_center(box)[2] - initial[2]
        except ValueError as exc:
            return {"status": "failed", "message": str(exc), "_carry_monitor": carry_monitor}
        snap("after_lift")
        if lift < 0.025:
            return {"status": "failed", "message": "the chocolate box was not lifted clear of the tabletop",
                    "data": {"lift_m": lift}, "_carry_monitor": carry_monitor}
        phase["name"] = "carry"
        return {"status": "ok", "message": "chocolate box gripped from both sides, locked to the hand and lifted",
                # the same geometry a miss reports, so hits and misses can be compared (fix log #104)
                "data": {"box_target_robot_frame_m": [round(v, 3) for v in (rel[0], rel[1], rel[2] - GRASP_HEIGHT_OFFSET)],
                         "box_after_approach_robot_frame_m": [round(v, 3) for v in after_approach],
                         "box_held_robot_frame_m": [round(v, 3) for v in held_rel],
                         "lift_m": round(lift, 3), "finger_contacts": contacts, "connector_locked": True,
                         "hand_yaw_deg": round(float(np.degrees(np.arctan2(axis[1], axis[0]))), 1)},
                "_carry_monitor": carry_monitor}

    STRAY_BOX_RADIUS_M = 0.10

    def release_stray_box(self, stopped=lambda: False):
        """Scene start: a chocolate box still in the right hand from an earlier process (fix log #79). The carry state
        lived in that process, so a new session did not know the hand was closed around a box; Webots keeps the finger
        targets, so the box stayed clamped (connector unlocked) and spoiled the next grasp. A box whose centre is within
        STRAY_BOX_RADIUS_M of the grasp centre is let go only when a TABLE top is under it (house.landing_surface): connector
        unlocked, fingers opened, the measured position before and after returned. Over anything else (the floor, a bed,
        the station deck) it is NOT let go (fix log #102, live 8 Dec: released over the bedroom floor, the blue box of table
        3 fell there and the NAO's hand cannot reach the floor): it is returned with "kept_in_hand" and the session adopts
        it (adopt_held_box) and carries it home. None when no box is in the hand."""
        try:
            hand = self._right_grasp_center()
            nodes = self._named_root_nodes()
        except (ValueError, AttributeError):
            return None
        near = []
        self._stray_names = {}
        for index, item in enumerate(house.ITEMS):
            if not item["label"].endswith(" chocolate box"): continue
            node = nodes.get(f"{item['label'].replace(' ', '_')}_{index}")
            if node is None: continue
            try: center = self._box_center(node)
            except ValueError: continue
            if math.dist(center, hand) <= self.STRAY_BOX_RADIUS_M:
                near.append((item["label"], node, center, math.dist(center, hand)))
                self._stray_names[id(node)] = f"{item['label'].replace(' ', '_')}_{index}"
        if not near:
            return None
        # near the hand is not enough (a box on a table beside a hanging hand): it must touch a finger, or be at a height
        # where nothing in the house can hold it up (live 8 Dec: a box wedged against the palm at z 0.18 m touched no
        # finger, so it was never released and rode along in the hand through two later scene starts)
        finger_ids = self._finger_node_ids([f"RPhalanx{i}" for i in range(1, 9)])
        self.node.getContactPoints(True)
        for _label, node, _c, _d in near: node.getContactPoints()
        self.step(2)
        found = [(label, node, c, d) for label, node, c, d in near
                 if self._grasp_contacts(node, finger_ids) or house.box_support(*c) is None]
        if not found:
            return None
        kept = [(label, node, c, d, house.landing_surface(*c)) for label, node, c, d in found]
        if any(not str(land).startswith("table ") for *_, land in kept):
            return [{"box": label, "name": self._stray_names.get(id(node)), "kept_in_hand": True,
                     "distance_to_hand_m": round(d, 3), "before": [round(v, 3) for v in c], "would_land_on": land,
                     "still_in_hand": True} for label, node, c, d, land in kept]
        self.release_held_box(force=True)        # the lock, if any, was made by another process: isLocked() cannot see it
        # open the clamped fingers in steps the joint-trajectory limit accepts (0.35 rad per call; live 8 Dec,
        # stray_box_live: one 0 -> 1.0 rad call raised "RPhalanx7 change exceeds 0.35 radians" inside load_scene)
        names = [f"RPhalanx{i}" for i in range(1, 9)]
        try:
            pos = self.joint_positions()
            start = {n: float(pos[n]["position_rad"]) for n in names if n in pos and pos[n].get("position_rad") is not None}
        except Exception:
            start = {}
        start = {n: start.get(n, 0.0) for n in names}
        steps = max(1, math.ceil(max(abs(1.0 - v) for v in start.values()) / 0.3))
        for k in range(1, steps + 1):
            self.move_joints({n: start[n] + (1.0 - start[n]) * k / steps for n in names}, 0.4, stopped,
                             allow_contact_stop=True)
        self.step(max(1, math.ceil(1000 / self.dt)))                 # 1 s: the box settles where it falls
        out = []
        for label, node, before, dist in found:
            try: after = self._box_center(node)
            except ValueError: after = None
            out.append({"box": label, "distance_to_hand_m": round(dist, 3), "before": [round(v, 3) for v in before],
                        "after": None if after is None else [round(v, 3) for v in after],
                        "still_in_hand": after is not None and math.dist(after, self._right_grasp_center()) <= self.STRAY_BOX_RADIUS_M})
        return out

    def adopt_held_box(self, box, stopped=lambda: False):
        """Take over a chocolate box that is in the right hand but was gripped by an EARLIER process (fix log #102), so
        this session can carry it under the same safety monitor as a box it lifted itself. The earlier lock is a physical
        joint this process cannot see (isLocked() reads the world file's FALSE, #92): it is re-made here (unlock, lock at
        once, while the fingers still clamp the box), then the hold is measured (finger contacts, connector presence,
        box-in-hand offset) and the right arm is held while walking. Raises ValueError when the box cannot be locked."""
        import numpy as np
        from .reach_kinematics import ARM_JOINTS, hand_frame
        connector = self.hand_connector()
        connector_node = self.sup.getFromDevice(connector._tag)
        finger_ids = self._finger_node_ids([f"RPhalanx{i}" for i in range(1, 9)])
        self.node.getContactPoints(True); box.getContactPoints()
        self.step(2)
        contacts = self._grasp_contacts(box, finger_ids)
        if not connector.getPresence():
            raise ValueError("the box in the hand is outside the hand connector's reach; it cannot be locked for carrying")
        connector.unlock(); self.step(1)
        connector.lock(); self.step(2)
        if not connector.isLocked():
            raise ValueError("the hand connector did not lock onto the box in the hand")
        center = self._box_center(box)
        angles = self.arm_angles()
        g, axis, palm = hand_frame(tuple(angles[name] for name in ARM_JOINTS))
        basis = np.column_stack((axis, palm, np.cross(axis, palm)))
        self.held_box_coeffs = tuple(np.linalg.solve(basis, np.asarray(self._robot_relative(center)) - g).tolist())
        limit = max(house.CONNECTOR_DISTANCE, math.dist(connector_node.getPosition(), center)) + 0.01
        self.begin_carry()

        def watch():
            if stopped():
                return "chocolate-box transfer cancelled at a safe motion boundary"
            if self.node.getOrientation()[8] < 0.5:
                return "the robot fell while carrying the chocolate box"
            try:
                now = self._box_center(box)
            except ValueError:
                return "chocolate box pose became invalid"
            if not connector.isLocked():
                return "the hand connector released the chocolate box"
            if math.dist(connector_node.getPosition(), now) > limit:
                return "the chocolate box shifted away from the right hand"
            return None

        self._carry_monitor = watch
        return {"monitor": watch, "finger_contacts": contacts, "connector_locked": True,
                "box_center": [round(v, 4) for v in center], "upright": self.node and box.getOrientation()[8] >= 0.9}

    def release_held_box(self, force=False):
        """Unlock the hand connector (best effort, for recovery paths). `force`: unlock even when this controller believes
        the connector is open. isLocked() is this process's view, initialised from the world file (FALSE); a lock made by
        an EARLIER process is still a physical joint in Webots but reads unlocked here, so only an unconditional unlock()
        frees it (live 8 Dec, fix log #92: the red box rode along with the robot through three scene-start placements)."""
        try:
            connector = self.hand_connector()
            if force or connector.isLocked():
                connector.unlock()
                self.step(2)
        except ValueError:
            pass

    def place_chocolate_box(self, record, target, hand_target, table_item, table, protected_nodes, stopped,
                            arm_seed=None):
        """Lower the held box onto the target spot, unlock the connector once the box rests there, open the fingers and
        raise the hand off it."""
        from .reach_kinematics import PINCH_BOX_COEFFS, solve_pinch
        box = record["node"]
        finger_names = [f"RPhalanx{i}" for i in range(1, 9)]
        finger_ids = self._finger_node_ids(finger_names)
        try:
            connector = self.hand_connector()
            connector_node = self.sup.getFromDevice(connector._tag)
            limits = self._arm_limits()
            goal = [target[0], target[1], house.CHOCOLATE_BOX_CENTER_Z]
            rel = self._robot_relative([goal[0], goal[1], goal[2] + 0.003])
        except ValueError as exc:
            return {"status": "failed", "message": str(exc), "_released": False}
        coeffs = getattr(self, "held_box_coeffs", None) or PINCH_BOX_COEFFS
        down = solve_pinch(rel, limits, coeffs=coeffs, yaw_range=(-15.0, 20.0))
        if down is None:
            return {"status": "rejected", "message": "the placement spot is outside the hand's reach from here",
                    "data": {"spot_robot_frame_m": [round(v, 3) for v in rel]}, "_released": False}
        above = list(down)
        above[0] -= self.PINCH_LIFT_PITCH

        def carrying_watch():
            if stopped():
                return "chocolate-box transfer cancelled at a safe motion boundary"
            if self.node.getOrientation()[8] < 0.5:
                return "the robot fell while carrying the chocolate box"
            try:
                center = self._box_center(box)
            except ValueError as exc:
                return str(exc)
            if not connector.isLocked():
                return "the hand connector released the chocolate box"
            if math.dist(connector_node.getPosition(), center) > house.CONNECTOR_DISTANCE + 0.01:
                return "the chocolate box shifted away from the right hand"
            return self._manipulation_collision(box, protected_nodes, "place")

        result = self.move_arm_to(above, stopped, monitor=carrying_watch)
        if result["status"] != "ok":
            return {**result, "_released": False}
        for step in range(1, 7):
            result = self.move_arm_to([a + (b - a) * step / 6 for a, b in zip(above, down)], stopped,
                                      monitor=carrying_watch)
            if result["status"] != "ok":
                return {**result, "_released": False}
        try:
            center = self._box_center(box)
        except ValueError as exc:
            return {"status": "failed", "message": str(exc), "_released": False}
        if math.dist(center, goal) > 0.025:
            return {"status": "failed", "message": "the box did not reach the selected tabletop position",
                    "data": {"box_center": center}, "_released": False}

        connector.unlock()
        for _ in range(max(1, math.ceil(0.3 * 1000 / self.dt))):
            self.step()

        def release_watch():
            if stopped():
                return "chocolate-box transfer cancelled at a safe motion boundary"
            if self.node.getOrientation()[8] < 0.5:
                return "the robot fell while releasing the chocolate box"
            try:
                current = self._box_center(box)
            except ValueError as exc:
                return str(exc)
            if math.dist(current, goal) > 0.04:
                return "the chocolate box shifted before release was verified"
            return self._manipulation_collision(box, protected_nodes, "release")

        result = self._move_fingers(finger_names, 1.0, stopped, release_watch)
        if result["status"] != "ok":
            return {**result, "_released": True}
        # The box is released, but the arm stays HELD (gait clips leave it alone) until the robot has stepped back and
        # lowered it: live, ending the hold here let the stepping-back clip drive the raised arm down onto the table edge,
        # which blocked the step and jolted the placed box. The transfer ends the hold after lower_arm.
        self._carry_monitor = None
        self.held_box_coeffs = None
        try:
            released_at = self._box_center(box)
        except ValueError as exc:
            return {"status": "failed", "message": str(exc), "_released": True}

        def retract_watch():
            if self.node.getOrientation()[8] < 0.5:
                return "the robot fell while lifting its hand off the placed box"
            try:
                if math.dist(self._box_center(box), released_at) > 0.01:
                    return "the hand disturbed the placed box while lifting off"
            except ValueError as exc:
                return str(exc)
            return self._manipulation_collision(box, protected_nodes, "retract")

        for step in range(1, 6):
            retract = self.move_arm_to([a + (b - a) * step / 5 for a, b in zip(down, above)], lambda: False,
                                       monitor=retract_watch)
            if retract["status"] != "ok":
                return {**retract, "message": f"box released, but lifting the hand off it failed: {retract['message']}",
                        "_released": True}
        # Lift the open hand a second step (~16 cm above the box in all) before any walking: live, the stepping-back clip's
        # side-to-side body sway swept the open fingers, hovering ~8 cm up, across the placed box and tipped it over.
        clear = list(above); clear[0] -= self.PINCH_LIFT_PITCH
        for step in range(1, 4):
            retract = self.move_arm_to([a + (b - a) * step / 3 for a, b in zip(above, clear)], lambda: False,
                                       monitor=retract_watch)
            if retract["status"] != "ok":
                return {**retract, "message": f"box released, but raising the hand clear failed: {retract['message']}",
                        "_released": True}
        # Bring the hand back over the robot's own body before any step. Live contact log: with the arm still reaching out
        # over the table, the stepping-back clip pitched the torso, the hand dropped onto the table's front edge at
        # tabletop height, blocked the step and jolted the placed box. Rotating the arm upward first (shoulder pitch
        # toward -1.3 rad) moves the hand up and back, never through the table; folding the elbow then keeps it high and
        # close, behind the table edge.
        tuck_up = list(clear); tuck_up[0] = min(clear[0], -1.3)
        tuck = list(tuck_up); tuck[3] = max(clear[3], 1.35)
        for target in (tuck_up, tuck):
            retract = self.move_arm_to(target, lambda: False, monitor=retract_watch)
            if retract["status"] != "ok":
                return {**retract, "message": f"box released, but tucking the hand in failed: {retract['message']}",
                        "_released": True}
        bsx, bsy = house.box_world_size(table_item)
        for attempt in range(2):
            try:
                center = self._box_center(box)
            except ValueError as exc:
                return {"status": "failed", "message": str(exc), "_released": True}
            checks = {
                "on_tabletop_area": (abs(center[0] - table_item["x"]) + bsx / 2 <= table_item["sx"] / 2 + 0.005
                                     and abs(center[1] - table_item["y"]) + bsy / 2 <= table_item["sy"] / 2 + 0.005),
                "at_tabletop_height": abs(center[2] - house.CHOCOLATE_BOX_CENTER_Z) <= 0.02,
                "supported_by_table": self._box_supported_by(box, table),
                "free_of_fingers": not self._grasp_contacts(box, finger_ids),
                "connector_unlocked": not connector.isLocked(),
            }
            if all(checks.values()): break
            # A box still rocking after the release (or the hand still brushing it) is measured again once it has had time
            # to settle; a box off the table or at the wrong height stays a failure.
            if attempt == 0 and checks["on_tabletop_area"] and checks["at_tabletop_height"]:
                self.step(max(1, int(round(500 / self.dt))))           # 0.5 s (dt in ms)
                continue
            break
        if not all(checks.values()):
            failed = [k for k, ok in checks.items() if not ok]
            v = box.getVelocity(); r = box.getOrientation()
            return {"status": "failed", "message": f"the box was released but its placement could not be verified: {', '.join(failed)} failed",
                    "data": {"box_center": [round(c, 4) for c in center], "checks": checks,
                             "box_speed_mps": round(math.hypot(*v[:3]), 4), "box_upright_cos": round(r[8], 4)},
                    "_released": True}
        # The layout check: the box must stand in the slot it was put into (centre within SLOT_TOLERANCE_M of the slot
        # centre) and lie along the table. A box resting elsewhere on the table is safe but breaks the fixed row, so it
        # is reported as a failed placement with its measured position, never as success.
        from .table_manipulation import SLOT_TOLERANCE_M, SLOT_YAW_TOLERANCE_DEG, yaw_off_table_deg
        r = box.getOrientation()
        error = math.dist(center[:2], goal[:2])
        yaw_off = yaw_off_table_deg(math.degrees(math.atan2(r[3], r[0])), table_item)
        layout = {"placement_error_m": round(error, 4), "yaw_off_table_deg": round(yaw_off, 1)}
        if error > SLOT_TOLERANCE_M or yaw_off > SLOT_YAW_TOLERANCE_DEG:
            return {"status": "failed",
                    "message": (f"the box was released on the table but not in its slot: {error * 1000:.1f} mm from the slot "
                                f"centre (limit {SLOT_TOLERANCE_M * 1000:.0f} mm), turned {yaw_off:.1f} degrees from the table "
                                f"axis (limit {SLOT_YAW_TOLERANCE_DEG:.0f})"),
                    "data": {"box_center": [round(v, 4) for v in center], "slot_target": [round(goal[0], 4), round(goal[1], 4)],
                             **layout, "table_supported": True}, "_released": True}
        return {"status": "ok", "message": "chocolate box placed and released on the destination table",
                "data": {"box_center": [round(v, 4) for v in center], **layout,
                         "table_supported": True}, "_released": True}

    def _named_root_nodes(self):
        children = self.sup.getRoot().getField("children")
        nodes = {}
        for i in range(children.getCount()):
            node = children.getMFNode(i)
            field = node.getField("name")
            if not field:
                continue
            name = field.getSFString()
            if not name:
                continue
            if name in nodes:
                raise ValueError(f"duplicate world object name {name!r}")
            nodes[name] = node
        return nodes

    def table_node(self, number, nodes=None):
        item_index, item = next(((i, obj) for i, obj in enumerate(house.ITEMS)
                                 if obj["label"] == f"table {number}"), (None, None))
        if item is None:
            raise ValueError(f"table {number} is not in the house map")
        nodes = nodes or self._named_root_nodes()
        name = f"table_{number}_{item_index}"
        node = nodes.get(name)
        if node is None:
            raise ValueError(f"table {number} is missing from the Webots world; reload the generated house")
        position = node.getPosition()
        if not all(math.isfinite(v) for v in position) or math.dist(position, [item["x"], item["y"], item["z"]]) > 0.005:
            raise ValueError(f"table {number} does not match the current house layout; reload the generated world")
        return item, node

    def chocolate_box_records(self, nodes=None, allow_tipped=False):
        """Every chocolate box with its pose. A tipped box raises ValueError unless `allow_tipped`; then it is returned
        with "tipped": True, so one fallen box elsewhere does not block every transfer (live 8 Dec, box_routes3: a red box
        knocked off table 2 made every later transfer in the house fail in under a second, fix log #96)."""
        nodes = nodes or self._named_root_nodes()
        records = []
        metadata = {(box["colour"], round(box["x"], 3), round(box["y"], 3)): box
                    for box in house.CHOCOLATE_BOXES}
        for index, item in enumerate(house.ITEMS):
            label = item["label"]
            if not label.endswith(" chocolate box"):
                continue
            name = f"{label.replace(' ', '_')}_{index}"
            node = nodes.get(name)
            if node is None:
                raise ValueError(f"{label} is missing from the Webots world; reload the generated house")
            colour = label.removesuffix(" chocolate box")
            original = metadata.get((colour, round(item["x"], 3), round(item["y"], 3)))
            if original is None:
                raise ValueError(f"no house-map record exists for {label}")
            collision_field = node.getField("boundingObject")
            collision = collision_field.getSFNode() if collision_field else None
            offset = collision.getField("translation") if collision and collision.getTypeName() == "Pose" else None
            children = collision.getField("children") if collision and collision.getTypeName() == "Pose" else None
            geometry = children.getMFNode(0) if children and children.getCount() == 1 else None
            size = geometry.getField("size") if geometry and geometry.getTypeName() == "Box" else None
            physics_field = node.getField("physics")
            physics = physics_field.getSFNode() if physics_field else None
            mass = physics.getField("mass") if physics else None
            offset_value = offset.getSFVec3f() if offset else ()
            size_value = size.getSFVec3f() if size else ()
            mass_value = mass.getSFFloat() if mass else float("nan")
            if (not offset or not size or not mass
                    or not all(math.isfinite(v) for v in (*offset_value, *size_value, mass_value))
                    or math.dist(offset_value, [0, 0, house.CHOCOLATE_BOX_HEIGHT / 2]) > 0.001
                    or math.dist(size_value, [*house.CHOCOLATE_BOX_SIZE, item["sz"]]) > 0.001
                    or abs(mass_value - item["mass"]) > 0.001):
                raise ValueError(f"{label} collision shape or mass differs from the house map")
            position, rotation = node.getPosition(), node.getOrientation()
            if not all(math.isfinite(v) for v in (*position, *rotation)):
                raise ValueError(f"{label} has an invalid Webots pose")
            tipped = rotation[8] < 0.9
            if tipped and not allow_tipped:
                raise ValueError(f"{label} is tipped over and cannot be safely grasped")
            center = [position[i] + rotation[3 * i + 2] * house.CHOCOLATE_BOX_HEIGHT / 2 for i in range(3)]
            records.append({"name": name, "item": item, "node": node, "colour": colour,
                            "initial_table": original["table"], "position": position, "center": center,
                            "tipped": tipped})
        return records

    def _grasp_contact_debug(self, prop):
        position = prop.getPosition()
        nearby = []
        for contact in self.node.getContactPoints(True):
            if math.dist(contact.point, position) > 0.05: continue
            part = self.sup.getFromId(contact.node_id)
            field = part.getField("name") if part else None
            nearby.append({"node_id": contact.node_id, "name": field.getSFString() if field else None,
                           "point": contact.point})
        return {"robot_contacts_near_prop": nearby, "prop_contacts": [p.point for p in prop.getContactPoints()]}

    FINGER_SIDE = ("RPhalanx1", "RPhalanx2", "RPhalanx3", "RPhalanx4", "RPhalanx5", "RPhalanx6")
    THUMB_SIDE = ("RPhalanx7", "RPhalanx8")

    @classmethod
    def _contact_sides(cls, contacts):
        return {"finger_side": [c for c in contacts if c in cls.FINGER_SIDE],
                "thumb_side": [c for c in contacts if c in cls.THUMB_SIDE]}

    def _grasp_snapshot(self, box, connector_node, finger_ids):
        """Hand (connector) and box pose, world and robot frame, and the box relative to the hand: in the robot frame
        (forward, left, up) and in the hand frame (the connector's own x, y, z axes)."""
        def rpy(R):                                       # row-major 3x3 -> roll, pitch, yaw in degrees (ZYX)
            return [round(math.degrees(v), 1) for v in (math.atan2(R[7], R[8]),
                                                         math.asin(max(-1.0, min(1.0, -R[6]))),
                                                         math.atan2(R[3], R[0]))]
        Rr = self.node.getOrientation()
        def to_robot(R):                                  # Rr^T R
            return [sum(Rr[3 * k + i] * R[3 * k + j] for k in range(3)) for i in range(3) for j in range(3)]
        hp, hR = connector_node.getPosition(), connector_node.getOrientation()
        bp, bR = self._box_center(box), box.getOrientation()
        d = [bp[i] - hp[i] for i in range(3)]
        in_hand = [sum(hR[3 * k + j] * d[k] for k in range(3)) for j in range(3)]
        rel_robot = [a - b for a, b in zip(self._robot_relative(bp), self._robot_relative(hp))]
        contacts = self._grasp_contacts(box, finger_ids)
        return {"hand_world": [round(v, 4) for v in hp], "hand_robot": [round(v, 4) for v in self._robot_relative(hp)],
                "hand_rpy_robot_deg": rpy(to_robot(hR)),
                "box_world": [round(v, 4) for v in bp], "box_robot": [round(v, 4) for v in self._robot_relative(bp)],
                "box_rpy_world_deg": rpy(bR), "box_upright_cos": round(bR[8], 4),
                "box_minus_hand_robot_m": [round(v, 4) for v in rel_robot],
                "box_minus_hand_in_hand_frame_m": [round(v, 4) for v in in_hand],
                "hand_box_distance_m": round(math.dist(bp, hp), 4),
                "lateral_offset_m": round(rel_robot[1], 4), "forward_offset_m": round(rel_robot[0], 4),
                **self._contact_sides(contacts)}

    @staticmethod
    def _opposing_grasp_contacts(contacts):
        return any(name in contacts for name in ("RPhalanx1", "RPhalanx2", "RPhalanx3",
                                                  "RPhalanx4", "RPhalanx5", "RPhalanx6")) and any(
            name in contacts for name in ("RPhalanx7", "RPhalanx8"))

    def _with_awake_physics(self, run):
        """Run `run` with Webots physics sleeping delayed (otherwise contact points vanish while a held box is motionless)."""
        children = self.sup.getRoot().getField("children")
        worlds = [children.getMFNode(i) for i in range(children.getCount())
                  if children.getMFNode(i).getTypeName() == "WorldInfo"]
        if len(worlds) != 1:
            return {"status": "rejected", "message": "the world must contain exactly one WorldInfo node"}
        field = worlds[0].getField("physicsDisableTime")
        if not field:
            return {"status": "rejected", "message": "cannot inspect the world physics sleep setting"}
        previous = field.getSFFloat()
        if not math.isfinite(previous) or previous < 0:
            return {"status": "rejected", "message": "world physics sleep setting is invalid"}
        try:
            if previous < 10:
                field.setSFFloat(10.0)
            return run()
        finally:
            if previous < 10:
                field.setSFFloat(previous)

    def test_grasp(self, stopped):
        fingers = [f"RPhalanx{i}" for i in range(1, 9)]
        if any(self.sup.getFromDef(name) is not None for name in ("ORBIT_GRASP_TEST_PROP", "ORBIT_GRASP_TEST_STAND")):
            return {"status": "rejected", "message": "a grasp test fixture already exists; remove it before another test"}
        shoulder = self.joint_positions()["RShoulderPitch"]["position_rad"]
        # The test starts from a relaxed (hanging) right shoulder. After another arm task (live sweep 2026-12-04: reach_point
        # just before) the arm is raised; lower the shoulder toward 1.4 rad in steps the joint check allows instead of refusing.
        for _ in range(8):
            if 1.2 <= shoulder <= 1.6:
                break
            result = self.move_joints({"RShoulderPitch": shoulder + max(-0.3, min(0.3, 1.4 - shoulder))}, 1.5, stopped)
            if result["status"] != "ok":
                return {**result, "message": f"could not relax the right shoulder before the grasp test: {result['message']}"}
            shoulder = self.joint_positions()["RShoulderPitch"]["position_rad"]
        if not 1.2 <= shoulder <= 1.6:
            return {"status": "rejected", "message": "the grasp test requires a relaxed right shoulder near 1.4 radians"}
        for target in (1.0, 0.8):
            shoulder = self.joint_positions()["RShoulderPitch"]["position_rad"]
            result = self.move_joints({"RShoulderPitch": max(target, shoulder - 0.3)}, 2.0, stopped)
            if result["status"] != "ok": return result
        for target in (0.3, 0.6, 0.9, 1.0):
            positions = self.joint_positions()
            targets = {name: min(max(target, positions[name]["position_rad"]),
                                 positions[name]["position_rad"] + 0.3, 1.0) for name in fingers}
            result = self.move_joints(targets, 2.0, stopped)
            if result["status"] != "ok": return result
        finger_ids = self._finger_node_ids(fingers)
        center = self._right_grasp_center()
        # The prop is a chocolate-box-sized block (2.5 x 2.5 x 3 cm), the object this hand is made to pinch. It was a 12 mm
        # sphere balanced on a 15 mm pedestal: live (2026-12-04) the first 0.1 rad of finger closure rolled it off.
        bx, by = house.CHOCOLATE_BOX_SIZE; bz = house.CHOCOLATE_BOX_HEIGHT
        radius = bz / 2
        height = center[2] - radius
        robot_position = self.node.getPosition()
        if not (0.08 <= height <= 0.40 and 0.14 <= math.dist(center[:2], robot_position[:2]) <= 0.36):
            return {"status": "rejected", "message": "the current wrist pose is unsuitable for the floor-supported grasp test"}
        children = self.sup.getRoot().getField("children")
        children.importMFNodeFromString(-1,
            f'DEF ORBIT_GRASP_TEST_STAND Solid {{ translation {center[0]} {center[1]} {height / 2} '
            f'name "orbit_grasp_test_stand" children [ Shape {{ appearance PBRAppearance {{ baseColor 0.3 0.3 0.3 '
            f'roughness 0.8 }} geometry Cylinder {{ radius 0.02 height {height} }} }} ] '
            f'boundingObject Cylinder {{ radius 0.02 height {height} }} }}')
        stand = self.sup.getFromDef("ORBIT_GRASP_TEST_STAND")
        if stand is None:
            return {"status": "failed", "message": "Webots did not create the grasp test stand"}
        try:
            children.importMFNodeFromString(-1,
                f'DEF ORBIT_GRASP_TEST_PROP Solid {{ translation {center[0]} {center[1]} {center[2]} '
                f'name "orbit_grasp_test_prop" children [ Shape {{ appearance PBRAppearance {{ baseColor 0.9 0.25 0.1 '
                f'roughness 0.8 }} geometry Box {{ size {bx} {by} {bz} }} }} ] '
                f'boundingObject Box {{ size {bx} {by} {bz} }} physics Physics {{ density -1 mass 0.02 }} }}')
            prop = self.sup.getFromDef("ORBIT_GRASP_TEST_PROP")
            if prop is None:
                return {"status": "failed", "message": "Webots did not create the grasp test prop"}
            try:
                return self._run_grasp_test(prop, fingers, finger_ids, center, stopped)
            finally:
                prop.remove()
        finally:
            stand.remove()
            self.step()

    def _run_grasp_test(self, prop, fingers, finger_ids, center, stopped):
        for _ in range(max(1, math.ceil(0.5 * 1000 / self.dt))):
            if stopped() or self.node.getOrientation()[8] < 0.5:
                return {"status": "cancelled" if stopped() else "failed", "message": "grasp test stopped before closing"}
            self.step()
        initial = prop.getPosition()
        if math.dist(initial, center) > 0.02:
            return {"status": "failed", "message": "the test prop moved away before the grasp attempt",
                    "data": {"placed_at": center, "prop_position": initial}}
        samples = []
        for target in (0.9, 0.8, 0.7, 0.6, 0.5, 0.4, 0.3, 0.2, 0.1, 0.0):
            positions = self.joint_positions()
            targets = {name: max(target, positions[name]["position_rad"] - 0.1, 0.0) for name in fingers}
            result = self.move_joints(targets, 1.0, stopped, allow_contact_stop=True)
            if result["status"] != "ok": return result
            contacts = self._grasp_contacts(prop, finger_ids)
            prop_position = prop.getPosition()
            sample = {"target_rad": target, "finger_contacts": contacts, "prop_position": prop_position}
            if target <= 0.6:
                sample.update(self._grasp_contact_debug(prop))
            samples.append(sample)
            if self._opposing_grasp_contacts(contacts):
                break
            if math.dist(initial, prop_position) > 0.02:
                return {"status": "failed", "message": "the prop moved away during finger closure",
                        "data": {"placed_at": center, "samples": samples}}
        if not self._opposing_grasp_contacts(contacts):
            return {"status": "failed", "message": "opposing finger contacts with the test prop were not detected",
                    "data": {"finger_contacts": contacts, "lift_m": 0.0,
                             "placed_at": center, "prop_position": prop.getPosition(), "samples": samples}}
        if self.GRASP_TEST_SQUEEZE_RAD > 0:
            positions = self.joint_positions()
            squeeze = {name: max(0.0, positions[name]["position_rad"] - self.GRASP_TEST_SQUEEZE_RAD) for name in fingers}
            result = self.move_joints(squeeze, 0.8, stopped, allow_contact_stop=True)
            if result["status"] != "ok": return result
            contacts = self._grasp_contacts(prop, finger_ids)
            if not self._opposing_grasp_contacts(contacts):
                return {"status": "failed", "message": "the fingers lost the test prop while squeezing",
                        "data": {"finger_contacts": contacts, "lift_m": 0.0, "prop_removed_after_test": True}}
        positions = self.joint_positions()
        shoulder = positions["RShoulderPitch"]["position_rad"]
        lift_s = self.GRASP_TEST_LIFT_S if self.GRASP_TEST_SQUEEZE_RAD > 0 else 2.0
        result = self.move_joints({"RShoulderPitch": shoulder - 0.3}, lift_s, stopped)
        if result["status"] != "ok": return result
        lift = prop.getPosition()[2] - initial[2]
        for _ in range(max(1, math.ceil(0.5 * 1000 / self.dt))):
            if stopped() or self.node.getOrientation()[8] < 0.5:
                return {"status": "cancelled" if stopped() else "failed", "message": "grasp test stopped during hold verification"}
            self.step()
            contacts = self._grasp_contacts(prop, finger_ids)
            lift = min(lift, prop.getPosition()[2] - initial[2])
            if lift < 0.015 or not self._opposing_grasp_contacts(contacts):
                return {"status": "failed", "message": "the test prop was not held and lifted",
                        "data": {"finger_contacts": contacts, "lift_m": lift, "prop_removed_after_test": True}}
        data = {"finger_contacts": contacts, "lift_m": lift, "prop_removed_after_test": True}
        return {"status": "ok", "message": "the test prop was lifted with finger contact", "data": data}

    def play_smooth(self, motion, stopped):
        if motion not in self._motions: self._motions[motion] = self._load_motion(motion)
        motors, rows = self._motions[motion]
        if not rows: raise ValueError(f"motion {motion!r} contains no keyframes")
        timed = [(0.0, rows[0][1])]
        for (t0, _), (t1, targets) in zip(rows, rows[1:]):
            if t1 <= t0: raise ValueError(f"motion {motion!r} has non-increasing timestamps")
            timed.append((timed[-1][0] + max(0.12, (t1 - t0) * 0.002), targets))
        if motion == "wave" and len(timed) > 2:
            reduced = [timed[0]]
            for i in range(1, len(timed) - 1):
                t0, a = reduced[-1]
                t1, b = timed[i]
                t2, c = timed[i + 1]
                fraction = (t1 - t0) / (t2 - t0)
                if not all(math.isclose(y, x + fraction * (z - x), rel_tol=0.0, abs_tol=1e-8)
                           for x, y, z in zip(a, b, c)):
                    reduced.append(timed[i])
            reduced.append(timed[-1])
            timed = reduced
        frames = [(3.0, timed[0][1])]
        frames.extend((t1 - t0, targets) for (t0, _), (t1, targets) in zip(timed, timed[1:]))
        return self._trajectory(motors, frames, stopped)

    # whole-body routines (motion_library) ----------------------------------------------------------------------------
    BALANCE_TOLERANCE_M = 0.03                  # centre of mass may be this far outside the support polygon ...
    BALANCE_PERSIST_S = 0.3                     # ... for at most this long
    TRACKING_LIMIT = {False: 0.35, True: 0.8}   # rad a joint may lag its command (standing / floor contact) before it counts as torque-saturated

    def measured_posture(self):
        """standing / sitting / lying_back / lying_front from the torso's real orientation and height."""
        up, forward = self.body_axes()
        if up < 0.5: return "lying_front" if forward < 0 else "lying_back"
        return "standing" if self.node.getPosition()[2] > 0.27 else "sitting"     # stand 0.30-0.33 m, crouch 0.23 m (live)

    def body_axes(self):
        """(torso up-axis z, torso forward-axis z): lying face down has forward z < -0.5, on the back > 0.5."""
        R = self.node.getOrientation()
        return R[8], R[6]

    def _foot_state(self):
        from .motion_library import foot_corners
        feet = []
        for name in ("LFsr", "RFsr"):
            device = self.sup.getDevice(name)
            if device is None: continue
            if device.getSamplingPeriod() <= 0: device.enable(self.dt)
            values = device.getValues()                      # a ctypes pointer to 3 doubles (force-3d): index, no len()
            force = float(values[2]) if values is not None and math.isfinite(values[2]) else 0.0
            node = self.sup.getFromDevice(device._tag) if hasattr(self.sup, "getFromDevice") else None   # the binding takes the device tag
            feet.append((force, foot_corners(node.getPosition(), node.getOrientation()) if node is not None else [],
                         node.getPosition()[2] if node is not None else None))
        return feet

    FOOT_GROUNDED_M = 0.015     # an unloaded sole this close to the lowest sole is still on the floor (weight shift)

    def _support_feet(self, min_force):
        """[(force, corners)] for support_margin. A foot whose force sensor reads below the load threshold but whose sole
        is within FOOT_GROUNDED_M of the lowest sole counts as support: during a slow lateral weight shift (live, TaiChi)
        the whole load sits on one FSR for ~0.2 s while the other sole still rests on the floor, and measuring against the
        single loaded foot reported the centre of mass 12-15 cm "outside" while the robot stayed upright."""
        feet = self._foot_state()
        heights = [z for _, _, z in feet if z is not None]
        lowest = min(heights) if heights else None
        out = []
        for force, corners, z in feet:
            grounded = lowest is not None and z is not None and z - lowest <= self.FOOT_GROUNDED_M
            out.append((max(force, min_force) if grounded and corners else force, corners))
        return out

    def _settle_stance(self, timeout_s=3.0):
        """After a guard stop: step until both feet carry the body again (sum of FSR forces >= 80 % of the body weight,
        each foot >= 20 %) or the timeout passes. -> True when settled. The next command then starts from a quiet stance
        (live sweep: commands sent straight after a stopped TaiChi found no loaded foot and lagging joints)."""
        from .motion_library import BODY_WEIGHT_N
        dt = self.dt / 1000.0
        for _ in range(max(1, int(timeout_s / dt))):
            forces = [f for f, _, _ in self._foot_state()]
            if len(forces) == 2 and sum(forces) >= 0.8 * BODY_WEIGHT_N and min(forces) >= 0.2 * BODY_WEIGHT_N:
                return True
            self.step()
        return False

    def _routine_frames(self, routine):
        """-> (joint names, [(duration_s, {joint: angle})]) for a library routine or a recorded clip."""
        from .motion_library import read_motion_file
        if routine.clip is None:
            names = sorted({j for _, pose in routine.frames for j in pose})
            return names, [(d, dict(pose)) for d, pose in routine.frames]
        names, rows = read_motion_file(os.path.join(self.motion_dir, routine.clip))
        frames, previous = [], rows[0][0]
        for k, (t, angles) in enumerate(rows):
            frames.append((2.5 if k == 0 else max(0.05, t - previous), dict(zip(names, angles))))
            previous = t
        return names, frames

    def play_routine(self, routine, stopped):
        """Play a motion_library routine on the whole body with balance feedback. -> result dict.
        Before moving: every target is checked against the motor's real limits and the planned joint speeds against its
        maximum velocity. While moving (every step): torso tilt, the centre of mass against the support polygon of the
        loaded feet, and joint tracking (a joint lagging its command is torque-saturated). A violation held for 3 steps
        freezes the body and, for a standing routine, blends back to the start pose."""
        from .motion_library import BODY_WEIGHT_N, catmull_rom, min_jerk, support_margin
        names, frames = self._routine_frames(routine)
        motors = [self.sup.getDevice(n) for n in names]
        if any(m is None for m in motors):
            raise ValueError(f"{routine.name}: the NAO model has no motor for {[n for n, m in zip(names, motors) if m is None]}")
        sensors = [m.getPositionSensor() for m in motors]
        for sensor in sensors: sensor.enable(self.dt)
        self.step()
        start = [sensor.getValue() for sensor in sensors]
        if not all(math.isfinite(v) for v in start): raise ValueError("joint position sensors did not return finite values")
        limits = [(m.getMinPosition(), m.getMaxPosition()) for m in motors]
        for _, pose in frames:
            for name, (lo, hi) in zip(names, limits):
                if name in pose and not lo - 1e-6 <= pose[name] <= hi + 1e-6:
                    raise ValueError(f"{routine.name}: {name} target {pose[name]:.3f} is outside its limits [{lo:.3f}, {hi:.3f}]")
        if routine.restore_start:
            frames = frames + [(2.0, dict(zip(names, start)))]
        dt = self.dt / 1000.0
        if routine.blend == "clip":
            # recorded dynamic clip: replay at its own timing; the motors' controllers move at most at their max velocity
            t0 = self.sup.getTime(); elapsed = 0.0
            for k, (duration, pose) in enumerate(frames):
                elapsed += duration if k else 0.0
                while self.sup.getTime() - t0 < elapsed - 1e-9:
                    if stopped(): return self._freeze(motors, sensors, "cancelled", f"{routine.name} cancelled")
                    self.step()
                for motor, name in zip(motors, names):
                    if name in pose: set_motor_position(motor, pose[name])
            for _ in range(int(1.0 / dt)): self.step()
            return {"status": "ok", "message": f"{routine.name} complete", "data": {"duration_s": round(self.sup.getTime() - t0, 2)}}
        times, keyed = [0.0], [start]
        for duration, pose in frames:
            times.append(times[-1] + duration)
            keyed.append([min(max(pose.get(n, keyed[-1][i]), limits[i][0]), limits[i][1]) for i, n in enumerate(names)])
        shape = catmull_rom if routine.blend == "spline" else min_jerk
        series = [[q[i] for q in keyed] for i in range(len(names))]
        ticks = int(math.ceil(times[-1] / dt))
        for i, motor in enumerate(motors):                                   # velocity profile check before moving
            vmax = motor.getMaxVelocity()
            previous = series[i][0]
            for k in range(1, ticks + 1):
                value = shape(times, series[i], k * dt)
                if abs(value - previous) / dt > vmax * 0.95:
                    raise ValueError(f"{routine.name}: {names[i]} would move faster than its maximum velocity ({vmax:.1f} rad/s)")
                previous = value
        bad, off_balance, worst_margin, worst_tilt = 0, 0, None, 0.0
        for k in range(1, ticks + 1):
            if stopped(): return self._freeze(motors, sensors, "cancelled", f"{routine.name} cancelled")
            command = [min(max(shape(times, series[i], k * dt), limits[i][0]), limits[i][1]) for i in range(len(names))]
            for motor, value in zip(motors, command): motor.setPosition(value)
            self.step()
            up, _ = self.body_axes()
            tilt = math.degrees(math.acos(max(-1.0, min(1.0, up))))
            worst_tilt = max(worst_tilt, tilt)
            reason, checked = None, False
            if not routine.lying and up < 0.5:
                return {**self._freeze(motors, sensors, "failed", f"{routine.name}: the robot fell"), "fell": True}
            if not routine.lying and tilt > routine.max_tilt_deg:
                reason = f"torso tilted {tilt:.0f} degrees (limit {routine.max_tilt_deg:.0f})"
            if routine.balance and k % 2 == 0:
                # Centre of mass vs the support polygon of the loaded feet. A slow routine may pass briefly outside
                # (a foot touching below the load threshold, dynamic sway), so only a violation that persists for
                # BALANCE_PERSIST_S beyond BALANCE_TOLERANCE_M counts.
                checked = True
                com = self.node.getCenterOfMass()
                margin = support_margin((com[0], com[1]), self._support_feet(0.1 * BODY_WEIGHT_N), 0.1 * BODY_WEIGHT_N)
                if margin is not None: worst_margin = margin if worst_margin is None else min(worst_margin, margin)
                outside = margin is None or margin < -self.BALANCE_TOLERANCE_M
                off_balance = off_balance + 1 if outside else 0
                if off_balance * 2 * dt >= self.BALANCE_PERSIST_S:
                    reason = reason or ("no foot is carrying weight" if margin is None
                                        else f"centre of mass {100 * -margin:.1f} cm outside the support polygon")
            if reason is None and k % 5 == 0:
                lag = max(abs(sensor.getValue() - c) for sensor, c in zip(sensors, command))
                if lag > self.TRACKING_LIMIT[routine.lying]:
                    reason = f"a joint lags its command by {lag:.2f} rad (torque limit)"
            bad = bad + 1 if reason else (bad if checked is False and k % 5 else 0)
            if bad >= 3 or (reason and "centre of mass" in reason) or (reason and "no foot" in reason):
                result = self._freeze(motors, sensors, "failed", f"{routine.name} stopped by the balance guard: {reason}")
                if not routine.lying and routine.restore_start:          # recover: blend back to the pose it started from
                    current = [sensor.getValue() for sensor in sensors]
                    n = int(2.0 / dt)
                    for j in range(1, n + 1):
                        u = j / n; b = u * u * u * (10 + u * (-15 + 6 * u))
                        for motor, a, z in zip(motors, current, start): set_motor_position(motor, a + (z - a) * b)
                        self.step()
                    result["message"] += "; returned to the start pose"
                result["fell"] = self.body_axes()[0] < 0.5
                if not result["fell"] and not routine.lying:
                    result["stance_settled"] = self._settle_stance()
                return result
        for _ in range(int(0.6 / dt)): self.step()
        data = {"duration_s": round(times[-1], 2), "max_tilt_deg": round(worst_tilt, 1)}
        if worst_margin is not None: data["min_support_margin_m"] = round(worst_margin, 3)
        if not routine.lying and self.body_axes()[0] < 0.5:
            return {"status": "failed", "message": f"{routine.name}: the robot fell", "fell": True, "data": data}
        return {"status": "ok", "message": f"{routine.name} complete", "data": data}

    def _freeze(self, motors, sensors, status, message):
        for motor, sensor in zip(motors, sensors):
            value = sensor.getValue()
            if math.isfinite(value): set_motor_position(motor, value)
        self.step()
        return {"status": status, "message": message}

    ARM_SWING_GAIN = 0.45       # shoulder-pitch counter-swing per radian of hip-pitch difference (about +-0.15 rad at full stride)
    ARM_SWING_REST_MIN = 1.2    # only an arm hanging at the side (shoulder pitch above this) swings; a raised arm stays put

    def _arm_swing_plan(self, motion, motors):
        """Natural counter-swing for a forward stride: each arm swings opposite to the leg on its side, derived from the
        clip's own hip pitches, so it stays in phase and returns to rest as the stride ends standing. Held/raised arms are
        left alone (carrying a box, reaching)."""
        if motion not in ("forward", "backward"): return None
        names = [m.getName() for m in motors]
        if "LHipPitch" not in names or "RHipPitch" not in names: return None
        arms = []
        for side, sign in (("L", -1.0), ("R", 1.0)):
            name = f"{side}ShoulderPitch"
            motor = self.sup.getDevice(name)
            if motor is None or name in self._held_arm_joints: continue
            sensor = motor.getPositionSensor()
            if sensor is None: continue
            if sensor.getSamplingPeriod() <= 0: sensor.enable(self.dt)
            rest = sensor.getValue()
            if not math.isfinite(rest) or rest < self.ARM_SWING_REST_MIN: continue
            limit = 0.2
            arms.append((motor, min(rest, motor.getMaxPosition() - limit), sign))
        return {"lhip": names.index("LHipPitch"), "rhip": names.index("RHipPitch"), "arms": arms} if arms else None

    GAIT_TIME_SCALE = {}        # motion -> playback speed factor (>1 = faster); capped so no joint exceeds 95% of its motor velocity
    # Live (Webots R2027a): Forwards at 1.2x = 4.88 cm/s vs 4.21 at 1.0x, 7 mm drift, 0.4 deg tilt, no fall; the motors allow at
    # most ~1.23x. HumanoidSession sets this per stride: brisk in open space, 1.0x while carrying and on precise approaches.
    BRISK_SCALE = 1.2

    def set_pace(self, brisk):
        self.GAIT_TIME_SCALE = {"forward": self.BRISK_SCALE} if brisk else {}

    def _time_scale(self, motion, motors, rows):
        want = self.GAIT_TIME_SCALE.get(motion, 1.0)
        if want <= 1.0: return max(0.1, want)
        peak = [0.0] * len(motors)
        for (t0, a), (t1, b) in zip(rows, rows[1:]):
            if t1 > t0:
                for k in range(len(motors)): peak[k] = max(peak[k], abs(b[k] - a[k]) * 1000.0 / (t1 - t0))
        cap = min((0.95 * m.getMaxVelocity() / v) for m, v in zip(motors, peak) if v > 0)
        return max(1.0, min(want, cap))

    CHAIN_GAP_S = 0.25          # a forward stride chains into the previous one only if it follows within this simulated time
    FORWARD_CHAIN_FRAME = 13

    def play(self, motion):
        # The motors are driven from the .motion file here: Webots' Motion.isOver() reported "over" after ~0.26 s in this world, so the
        # turns never turned and the walk never walked.
        if (motion in REACH or motion in TURN_DEG) and self.arms_off_rest():
            # walk and turn with the arms hanging relaxed (and swinging), not stretched out from the last pose; an arm held
            # for a carry or a table approach (begin_carry) is left where it is
            try: self.relax_arms()
            except ValueError: pass                      # posture only: an arm that cannot be planned down stays as it is
        before = self.node.getPosition(); before_yaw = self._yaw_deg()
        if motion not in self._motions: self._motions[motion] = self._load_motion(motion)
        motors, rows = self._motions[motion]
        last, ended = self._last_motion_end
        if motion == "forward" and last == "forward" and self.sup.getTime() - ended <= self.CHAIN_GAP_S:
            # Continuous walking: Forwards.motion ends weight-shifted, matching its own frame 13 (0.04 rad over the 12 leg
            # joints) better than its frame 0 (0.14 rad). Restarting at frame 0 re-centred the weight and paused ~0.5 s every
            # stride; chained strides start at frame 13 instead. The first stride still starts and the last still ends standing.
            offset = rows[self.FORWARD_CHAIN_FRAME][0]
            rows = [(t - offset, a) for t, a in rows[self.FORWARD_CHAIN_FRAME:]]
        swing = self._arm_swing_plan(motion, motors)
        # The side-step clips also drive the arms (elbows bent 80 degrees, shoulders 1.75 rad) and left them so after the
        # step; while walking, turning or side-stepping the arms keep the relaxed pose (and swing on forward strides).
        from .motion_library import ARMS_DOWN
        skip_arms = set(ARMS_DOWN) if (motion in REACH or motion in TURN_DEG) else set()
        speed = self._time_scale(motion, motors, rows)
        t0 = self.sup.getTime()
        for t_ms, angles in rows:
            while (self.sup.getTime() - t0) * 1000.0 < t_ms / speed - 1e-6:
                self.step()
                if self.sup.getTime() - t0 > 30: raise RuntimeError(f"motion {motion} did not finish within 30 s of simulated time")
            for m, a in zip(motors, angles):
                if m.getName() not in self._held_arm_joints and m.getName() not in skip_arms:
                    set_motor_position(m, a)
            if swing:
                lead = angles[swing["lhip"]] - angles[swing["rhip"]]     # > 0: right leg ahead (hip pitch is negative forward)
                for motor, rest, sign in swing["arms"]:
                    set_motor_position(motor, rest + sign * self.ARM_SWING_GAIN * lead)
        self.step(1 if motion == "forward" else 10)       # the walking cycle already ends by easing into the standing pose
        self._last_motion_end = (motion, self.sup.getTime())
        # No supervisor correction: a turn that did not turn or a step that did not move is only counted. The caller
        # measures the pose after every motion and fails, replans or retries with real motions (the robot is never teleported).
        if motion in TURN_DEG and abs(_wrap(_wrap(self._yaw_deg() - before_yaw) - TURN_DEG[motion])) > abs(TURN_DEG[motion]) / 2:
            self.fallbacks += 1
        if motion in REACH:
            after = self.node.getPosition()
            if math.hypot(after[0] - before[0], after[1] - before[1]) < 0.02:
                self.fallbacks += 1
        self._sync_brush()
    def _yaw_deg(self):
        r = self.node.getOrientation(); return math.degrees(math.atan2(r[3], r[0]))
    def brush_pos(self):
        if self.brush is None: return None
        self._sync_brush()
        self.step(2)
        p = self.brush.getPosition(); return p[0], p[1]
    def sonar(self):
        vals = [d.getValue() for d in self.sonars]
        vals = [v for v in vals if 0.0 < v < 2.5]
        return min(vals) if vals else None
    def sonar_sides(self):
        """{"left": metres or None, "right": ...}: each chest sonar on its own (None: nothing within 2.5 m or no device)."""
        out = {"left": None, "right": None}
        for d in self.sonars:
            v = d.getValue(); side = "left" if d.getName().endswith("Left") else "right"
            out[side] = v if 0.0 < v < 2.5 else None
        return out
    def set_led(self, device, value):
        led = self.sup.getDevice(device)
        if led is None:
            return False
        led.set(value)
        self.step()
        return True
    def get_led(self, device):
        led = self.sup.getDevice(device)
        return None if led is None else led.get()
    FLOOR_CAM_PERIOD_STEPS = 8                  # ~6 frames per simulated second while walking

    def floor_frame(self):
        """One frame of the lower head camera with the camera's real pose: (bgra, width, height, hfov, position, R).
        The camera stays on while the robot walks (floor_camera_off ends it) so every stride sees the path ahead."""
        if self.floor_cam is None:
            cam = self.sup.getDevice("CameraBottom")
            if cam is None: return None
            cam.enable(self.dt * self.FLOOR_CAM_PERIOD_STEPS); self.floor_cam = cam
            self.step(self.FLOOR_CAM_PERIOD_STEPS + 1)
        # The camera renders a frame every period; the pose below is read now. Step to the next capture tick so the image
        # and the camera pose belong to the same instant (a frame from the end of the previous stride, projected with the
        # pose after it, shifts furniture edges onto open floor: live, that gave false obstacles beside a coffee table).
        period = self.dt * self.FLOOR_CAM_PERIOD_STEPS
        now = int(round(self.sup.getTime() * 1000))
        self.step(((period - now % period) % period) // self.dt)          # 0 when this step already captured one
        image = self.floor_cam.getImage()
        if not image: return None
        node = self.sup.getFromDevice(self.floor_cam._tag)
        return (image, self.floor_cam.getWidth(), self.floor_cam.getHeight(), self.floor_cam.getFov(),
                node.getPosition(), node.getOrientation())

    def floor_camera_off(self):
        if self.floor_cam is not None:
            self._camera_to_overlay_rate(self.floor_cam); self.floor_cam = None

    # --- the robot's camera overlays in the 3D view -------------------------------------------------------------------------
    # Webots draws every enabled camera as an overlay window; a disabled camera leaves its last (stale) frame on screen. Both
    # head cameras therefore keep rendering at a low rate (OVERLAY_PERIOD_STEPS) between the moments a tool needs a fresh
    # image, and a label above each overlay states where that camera looks: its world heading, the head's yaw relative to the
    # body, how far it tilts down, and its field of view. The overlays' size and place are kept in the world's .wbproj.
    OVERLAY_PERIOD_STEPS = 10                    # 5 frames per simulated second at the 20 ms step
    OVERLAY_LABEL_EVERY_STEPS = 8
    OVERLAY_LABEL_ID = 40                        # Supervisor label ids 40.. (the HUD uses 0-5 and 20-25)
    # beside (left of) each camera's overlay window, level with its top: webots/worlds/.orbit_house.wbproj puts the overlays
    # in a column at x 0.857, each about 180 px wide (CameraTop y 0.06, CameraBottom y 0.29, then the TV and laptop screens)
    OVERLAY_LABELS = {"CameraTop": ("TOP CAM", 0.762, 0.06), "CameraBottom": ("BOTTOM CAM", 0.762, 0.29)}

    def _overlay_cameras_on(self):
        for name in self.OVERLAY_LABELS:
            cam = self.sup.getDevice(name)
            if cam is None: continue
            self._overlay_cams[name] = (cam, self.sup.getFromDevice(cam._tag))
            if cam.getSamplingPeriod() <= 0: cam.enable(self.dt * self.OVERLAY_PERIOD_STEPS)

    def _camera_to_overlay_rate(self, cam):
        """After a tool used a camera at full rate: back to the overlay rate (not off, which would freeze its overlay)."""
        cam.enable(self.dt * self.OVERLAY_PERIOD_STEPS)

    def _overlay_labels(self):
        R = self.node.getOrientation(); body = math.degrees(math.atan2(R[3], R[0]))
        for k, (name, (cam, node)) in enumerate(self._overlay_cams.items()):
            title, x, y = self.OVERLAY_LABELS[name]
            C = node.getOrientation()                            # the image looks along the camera node's +x axis
            heading = math.degrees(math.atan2(C[3], C[0]))
            tilt = math.degrees(math.asin(max(-1.0, min(1.0, -C[6]))))
            text = (f"{title}  {heading % 360:03.0f}deg\n"
                    f"head {_wrap(heading - body):+.0f}  tilt {tilt:+.0f}\n"
                    f"FOV {math.degrees(cam.getFov()):.0f}deg  {1000 / max(1, cam.getSamplingPeriod()):.0f}fps")
            self.sup.setLabel(self.OVERLAY_LABEL_ID + 10 + k, text, x + 0.0012, y + 0.0025, 0.034, 0x000000, 0.25, "Lucida Console")
            self.sup.setLabel(self.OVERLAY_LABEL_ID + k, text, x, y, 0.034, 0xFFFF66, 0.0, "Lucida Console")

    def camera_view(self, name="CameraTop"):
        """One picture of a head camera (CameraTop, or CameraBottom: the lower one, tilted down) with the camera's real
        pose: (png, width, height, hfov, position, R)."""
        cam = self.sup.getDevice(name)
        if cam is None: return None
        cam.enable(self.dt); self.step(2)
        path = os.path.join(ROOT, "results_mcp", "nao_camera.png" if name == "CameraTop" else "nao_camera_bottom.png")
        os.makedirs(os.path.dirname(path), exist_ok=True)
        cam.saveImage(path, 100)
        node = self.sup.getFromDevice(cam._tag)
        view = (cam.getWidth(), cam.getHeight(), cam.getFov(), node.getPosition(), node.getOrientation())
        if name == "CameraBottom" and self.floor_cam is not None:    # still watching the floor: keep its walking rate
            cam.enable(self.dt * self.FLOOR_CAM_PERIOD_STEPS)
        else:
            self._camera_to_overlay_rate(cam)
        with open(path, "rb") as f: return (f.read(), *view)

    def camera_png(self):
        if self.cam is None:
            self.cam = self.sup.getDevice("CameraTop")
            if self.cam is None: return None
            self.cam.enable(self.dt); self.step(2)
        path = os.path.join(ROOT, "results_mcp", "nao_camera.png"); os.makedirs(os.path.dirname(path), exist_ok=True)
        self.cam.saveImage(path, 100)
        # a 640x480 camera rendered every step slows the whole simulation: back to the overlay rate until the next picture
        self._camera_to_overlay_rate(self.cam); self.cam = None
        with open(path, "rb") as f: return f.read()


def set_motor_position(motor, value):
    """Command a Webots position motor, clamped to its own limits. A position sensor can read a rounding error outside
    the range (RPhalanx7 measured -2.7e-12 rad with the limit at 0); commanding that value, or an interpolation starting
    from it, made Webots print a motor-limit warning on every step (fix log #106). Webots uses min = max = 0 for "no
    limits": such motors are not clamped. Requested targets are still validated strictly where they are planned."""
    lo, hi = motor.getMinPosition(), motor.getMaxPosition()
    if lo != 0.0 or hi != 0.0:
        value = min(max(value, lo), hi)
    motor.setPosition(value)

def find_motion_dir() -> str:
    """Webots' NAO motion files: WEBOTS_HOME/projects/robots/softbank/nao/motions (or webots/motions in this folder)."""
    from .webots_env import find_webots_home
    homes = [os.environ.get("WEBOTS_HOME", ""), find_webots_home() or ""]
    cands = [os.path.join(h, "projects", "robots", "softbank", "nao", "motions") for h in homes if h] + [os.path.join(ROOT, "webots", "motions")]
    for c in cands:
        if os.path.isfile(os.path.join(c, "Forwards.motion")): return c
    raise RuntimeError("NAO motion files not found. They come with Webots in projects/robots/softbank/nao/motions; set WEBOTS_HOME in .env "
                       "to your Webots folder, or copy the .motion files into webots/motions/.")

# --------------------------------------------------------------------------------------------------------------- guard
class HumanoidGuard:
    """Vetoes a walking motion whose predicted path (conservative reach, from the REPORTED pose) leaves the house or comes closer than
    ROBOT_R + MARGIN to a wall or furniture of the map, a bumped obstacle or a no-go zone. A robot that is already that close (after a
    bump) may only move so that it gets no closer. It never reads the simulator's state.

    While the floor brush is deployed (`brush` set by the session) the brush plate is part of the robot: it must keep BRUSH_MARGIN
    from the same walls, furniture and zones along a stride and over the whole arc it sweeps in a turn (the plate's corners
    reach 0.51 m from the robot's centre). Webots does not collide the plate (a kinematic Solid placed by the supervisor), so this
    check is what keeps it out of the furniture."""
    brush = None                                                 # (ahead, half length, half width) of the deployed plate, or None
    PLATE_STEPS = 5                                              # sample points per plate side: 8.5 cm x 6 cm spacing
    TURN_SWEEP_STEP_DEG = 10.0

    def _plate_points(self, x, y, yaw):
        a, hl, hw = self.brush; c, s = math.cos(yaw), math.sin(yaw); n = self.PLATE_STEPS - 1
        return [(x + f * c - l * s, y + f * s + l * c)
                for f in (a - hl + 2 * hl * i / n for i in range(n + 1)) for l in (-hw + 2 * hw * j / n for j in range(n + 1))]

    def _plate_gap(self, x, y, yaw, room, objects, zones):
        """Smallest gap between the brush plate and anything it must not touch: (gap m, what); negative = overlapping."""
        w, h = room; best = (float("inf"), None)
        for px, py in self._plate_points(x, y, yaw):
            g = min(px, py, w - px, h - py)
            if g < best[0]: best = (g, "outer wall")
            for o in objects:
                g = self._gap(px, py, o)
                if g < best[0]: best = (g, o)
            for z in zones:
                g = math.hypot(px - z["x"], py - z["y"]) - z["r"]
                if g < best[0]: best = (g, {"label": "no-go zone", "x": z["x"], "y": z["y"]})
        return best

    def _plate_veto(self, poses, room, objects, zones):
        """poses: (x, y, yaw rad) along the motion, the first one the current pose. A plate that already touches something may
        only move so that it gets no closer (backing out of a corner stays possible)."""
        g0, _ = self._plate_gap(*poses[0], room, objects, zones)
        for x, y, yaw in poses[1:]:
            g, what = self._plate_gap(x, y, yaw, room, objects, zones)
            if g < BRUSH_MARGIN and g < g0 - 1e-9:
                where = "the outer wall" if what == "outer wall" else f"the {what.get('label', 'obstacle')} at ({what['x']:.2f}, {what['y']:.2f})"
                return f"the cleaning brush would hit {where} (plate gap {g:.2f} m)"
        return None

    def turn_check(self, motion, pose, room, objects, zones):
        if self.brush is None or motion not in TURN_DEG: return None
        x, y, yaw = pose[0], pose[1], math.radians(pose[2]); total = TURN_DEG[motion]
        n = max(1, int(math.ceil(abs(total) / self.TURN_SWEEP_STEP_DEG)))
        return self._plate_veto([(x, y, yaw + math.radians(total) * k / n) for k in range(n + 1)], room, objects, zones)

    @staticmethod
    def _gap(px, py, o):                                         # distance outside the box, per axis (negative = inside)
        return max(abs(px - o["x"]) - o["sx"] / 2, abs(py - o["y"]) - o["sy"] / 2)
    def check(self, motion, pose, room, objects, zones, clearance_overrides=None, reach_overrides=None):
        if motion in TURN_DEG: return self.turn_check(motion, pose, room, objects, zones)
        if motion not in REACH: return None
        clearance_overrides = clearance_overrides or {}
        reach_overrides = reach_overrides or {}
        x, y, yaw = pose[0], pose[1], math.radians(pose[2])
        f, l = reach_overrides.get(motion, REACH[motion])
        w, h = room; c, s = math.cos(yaw), math.sin(yaw)
        for k in range(1, 9):
            px, py = x + (f * c - l * s) * k / 8, y + (f * s + l * c) * k / 8
            if not (ROBOT_R <= px <= w - ROBOT_R and ROBOT_R <= py <= h - ROBOT_R): return f"would leave the house near ({px:.2f}, {py:.2f})"
            for o in objects:
                g = self._gap(px, py, o)
                need = clearance_overrides.get(o.get("label"), ROBOT_R + MARGIN)
                if g + 1e-6 < need and g < self._gap(x, y, o) - 1e-9:
                    return f"would come too close to the {o['label']} at ({o['x']:.2f}, {o['y']:.2f})"
            for z in zones:
                d = math.hypot(px - z["x"], py - z["y"])
                if d < z["r"] + ROBOT_R and d < math.hypot(x - z["x"], y - z["y"]) - 1e-9:
                    return f"would enter the no-go zone around ({z['x']:.2f}, {z['y']:.2f})"
        if self.brush is not None:
            return self._plate_veto([(x + (f * c - l * s) * k / 8, y + (f * s + l * c) * k / 8, yaw) for k in range(9)],
                                    room, objects, zones)
        return None

# --------------------------------------------------------------------------------------------------------------- session
class HumanoidSession:
    robot_name = "NAO humanoid (Webots Nao.proto, 25 joints, top camera)"

    def __init__(self, sim="fake", max_calls: int = 300, log_dir=None, default_scene: str = "living_room", backend=None, memory=None,
                 attach_existing: bool = False):
        if backend is None and sim not in ("fake", "webots"): raise ValueError("the humanoid runs in --sim fake or --sim webots")
        self.sim, self._backend, self.max_calls, self.default_scene = sim, backend, max_calls, default_scene
        self.connection_state = "STARTING" if sim == "webots" else "CONNECTED"
        self._attach_existing = bool(attach_existing and sim == "webots")
        self._recovery_locked = self._attach_existing
        self.restart_required = False
        self._recovery_detail = None
        self._webots_watchdog_stop = threading.Event()
        self._webots_watchdog_thread = None
        self._webots_owner_pid = None
        self.guard = HumanoidGuard()
        self.room = (house.W, house.H)
        self.scene = None
        self.start_pose = None
        self._falls = 0
        self._task_progress_callback = None
        self._command_activity_lock = threading.RLock()
        self._command_activity_depth = 0
        self._command_led_restore_values = None
        self.cleaning = {"mode": "vacuum", "paused": False, "rooms": [], "cells": 0, "active": False}
        self.posture = "standing"                    # standing | sitting | lying_back | lying_front (motion_library)
        self.log_path = None
        if log_dir is None and os.environ.get("ORBIT_SESSION_LOG_DIR"):
            log_dir = os.environ["ORBIT_SESSION_LOG_DIR"]   # the test suite: audit logs and memory in a temporary folder
        if log_dir is not False:
            d = log_dir or os.path.join(ROOT, "results_mcp")
            try:
                os.makedirs(d, exist_ok=True)
                self.log_path = os.path.join(d, time.strftime("nao_session_%Y%m%dT%H%M%SZ", time.gmtime()) + f"_{os.getpid()}.jsonl")
            except OSError: self.log_path = None
        # memory: a NaoMemory, False/off, or None = the SQLite file next to the audit logs (off when log_dir is False, e.g. in tests)
        if memory is None and log_dir is not False:
            from .nao_memory import NaoMemory
            try: memory = NaoMemory(os.path.join(log_dir or os.path.join(ROOT, "results_mcp"), "nao_memory.db"))
            except Exception: memory = None
        self.memory = memory or None
        self._reset()
        if self._backend is not None and callable(getattr(self._backend, "set_led", None)):
            self._set_command_leds(active=False)
        if self._attach_existing:
            self.stopped = True

    @property
    def nao(self):
        if self.restart_required:
            raise RuntimeError(self._restart_message())
        if self._backend is None:
            self._backend = FakeNao() if self.sim == "fake" else WebotsNao()
            self.connection_state = "CONNECTED"
            if self.sim == "webots":
                self._start_webots_watchdog()
            if self._command_activity_depth == 0:
                self._set_command_leds(active=False)
        return self._backend

    def _set_command_leds(self, active):
        backend = self.nao
        if active:
            if self._command_led_restore_values is not None:
                raise RuntimeError("cannot start a command while prior LED state restoration is incomplete")
            restore_devices = (*COMMAND_AUX_LEDS, *COMMAND_EAR_LEDS)
            restore_values = {device: backend.get_led(device) for device in restore_devices}
            missing = [device for device, value in restore_values.items() if value is None]
            if missing:
                raise RuntimeError(f"could not read command LED state: {', '.join(missing)}")
            self._command_led_restore_values = restore_values
            targets = {device: COMMAND_EYE_ACTIVE for device in COMMAND_EYE_LEDS}
            targets.update({device: COMMAND_AUX_ACTIVE for device in COMMAND_AUX_LEDS})
            targets.update({device: COMMAND_EAR_ACTIVE for device in COMMAND_EAR_LEDS})
        else:
            targets = {device: COMMAND_EYE_IDLE for device in COMMAND_EYE_LEDS}
            if self._command_led_restore_values is not None:
                targets.update(self._command_led_restore_values)
        animate = getattr(backend, "set_ear_animation", None)
        if animate is not None and not active:
            animate(False)                    # stop first, so the restored idle ear values stay
        failed = [device for device, value in targets.items() if not backend.set_led(device, value)]
        if failed:
            state = "active" if active else "idle"
            raise RuntimeError(f"could not set {state} command LED(s): {', '.join(failed)}")
        if animate is not None and active:
            animate(True)
        if not active and self._command_led_restore_values is None:
            try:                                 # connect: a dark chest gets its idle glow (display only, best effort)
                if not backend.get_led("ChestBoard/Led"): backend.set_led("ChestBoard/Led", CHEST_IDLE_GLOW)
            except (RuntimeError, OSError, ConnectionError, AttributeError):
                pass
        if not active:
            self._command_led_restore_values = None

    def command_activity(self, action):
        """Run one command in a nested LED activity scope; only the outermost scope changes the LEDs."""
        with self._command_activity_lock:
            outermost = self._command_activity_depth == 0
            if outermost:
                try:
                    self._set_command_leds(active=True)
                except (RuntimeError, OSError, ConnectionError) as activation_error:
                    try:
                        self._set_command_leds(active=False)
                    except (RuntimeError, OSError, ConnectionError) as restore_error:
                        raise RuntimeError(
                            f"{activation_error}; command LED restoration also failed: {restore_error}"
                        ) from restore_error
                    raise
            self._command_activity_depth += 1
        try:
            return action()
        finally:
            with self._command_activity_lock:
                self._command_activity_depth -= 1
                idle = self._command_activity_depth == 0
                if idle:
                    self._set_command_leds(active=False)

    @staticmethod
    def _controller_owner_pid(port=None):
        """PID of the process listening on this session's controller port (the Webots it is attached to)."""
        if port is None:
            port = controller_endpoint()[1]
        if os.name != "nt" or port is None:
            return None
        import subprocess
        try:
            p = subprocess.run(
                ["netstat", "-ano", "-p", "tcp"],
                capture_output=True, text=True, timeout=1, check=False)
            for line in p.stdout.splitlines():
                fields = line.split()
                if len(fields) >= 5 and fields[0].upper() == "TCP" and fields[1].lower().endswith(f":{port}") and fields[-2].upper() == "LISTENING":
                    pid = int(fields[-1])
                    return pid
                if len(fields) >= 5 and fields[0].upper() == "TCP" and fields[1].lower().endswith(f":{port}") and fields[3].upper() == "LISTEN":
                    return int(fields[-1])
        except (OSError, ValueError, subprocess.SubprocessError):
            pass
        # Fallback for unusual Windows locale/output formatting.
        try:
            p = subprocess.run(
                ["powershell.exe", "-NoProfile", "-Command",
                 f"$c=Get-NetTCPConnection -State Listen -LocalPort {int(port)} -ErrorAction SilentlyContinue | Select-Object -First 1; "
                 "if($c){$c.OwningProcess}"],
                capture_output=True, text=True, timeout=2, check=False)
            value = p.stdout.strip().splitlines()
            return int(value[-1]) if value else None
        except (OSError, ValueError, subprocess.SubprocessError):
            return None

    def _webots_gone(self):
        """True when the Webots process this session was attached to no longer exists."""
        pid = self._webots_owner_pid
        if pid is None:
            return False
        try:
            import psutil
            return not psutil.pid_exists(pid)
        except ImportError:
            return False

    def _start_webots_watchdog(self):
        if self._webots_watchdog_thread and self._webots_watchdog_thread.is_alive():
            return
        owner = self._controller_owner_pid()
        self._webots_owner_pid = owner if owner is not None else None
        self._webots_watchdog_stop.clear()

        def watch():
            while not self._webots_watchdog_stop.wait(0.5):
                owner = self._controller_owner_pid()
                if owner is None:
                    if self._backend is not None and self._webots_gone():
                        self._backend = None
                        self._require_process_restart("Webots closed (no listener on the controller port)")
                    continue
                if self._webots_owner_pid is None:
                    self._webots_owner_pid = owner
                    continue
                if owner != self._webots_owner_pid:
                    self._webots_owner_pid = owner
                    if self._backend is not None:
                        self._backend = None
                        self._require_process_restart("Webots controller listener changed")

        self._webots_watchdog_thread = threading.Thread(target=watch, name="orbit-webots-watchdog", daemon=True)
        self._webots_watchdog_thread.start()

    def _refresh_webots_owner(self):
        """Invalidate a backend when Webots has been replaced between calls."""
        if self.sim != "webots" or self._backend is None:
            return
        owner = self._controller_owner_pid()
        if owner is None:
            # Webots closed: nobody listens on the port and the Webots this session was attached to has exited. A call
            # into the controller library now would wait for Webots forever, so require a fresh process instead.
            if self._webots_gone():
                self._backend = None
                self._require_process_restart("Webots closed (no listener on the controller port)")
            return
        if self._webots_owner_pid is None:
            self._webots_owner_pid = owner
            return
        if owner != self._webots_owner_pid:
            self._webots_owner_pid = owner
            self._backend = None
            self._require_process_restart("Webots controller listener changed")

    def _restart_message(self):
        detail = f" ({self._recovery_detail})" if self._recovery_detail else ""
        return ("Webots connection recovery requires a fresh MCP process" + detail +
                "; the interrupted action was not retried. Restart the MCP server, then call load_scene to unlock motion.")

    def _require_process_restart(self, detail):
        if self.sim != "webots":
            return
        if not self.restart_required:
            self.restart_required = True
            self.connection_state = "RESTART_REQUIRED"
            self._recovery_detail = str(detail)
            self._backend = None
            print(f"[orbit-mcp] RESTART_REQUIRED: {self._restart_message()}", file=sys.stderr)

    def _reset(self):
        self.selected_box = None
        self.bumps, self.zones, self.stopped, self.last_veto = [], [], False, None
        self.accuracy, self.replan_log, self.detections, self.covered, self.last_task, self.sweep_skipped = [], [], [], set(), None, 0
        self.replans = 0
        self.sonar_obs = []
        self.vision_nav, self.vision_frames, self.last_vision, self.dismissed_echoes = VISION_NAV, 0, None, 0
        self._dbg = {"target": None, "route": [], "next": None, "task": None, "plan": []}
        self.grasp_attempts = []                 # measured geometry of every chocolate-box grasp attempt (diagnostics)
        self.last_plan, self._plan_pattern = None, "full"
        self._landmarks = {}
        self._paused_task = None
        self._carry_state = None
        self._carry_monitor = None
        self.distance, self.motions, self.collisions, self.tasks, self.t0 = 0.0, 0, 0, [], time.time()
        self.calls = {"total": 0, "ok": 0, "rejected": 0, "vetoed": 0, "failed": 0, "error": 0}

    def robot_tools(self): return list(HUMANOID_TOOLS)

    def load_scene(self, scene: str = "living_room") -> dict:
        dock = getattr(self, "dock", None)
        if dock is None:
            return self._load_scene(scene)
        token = dock.before_call("load_scene", moves=True)
        try:
            return self._load_scene(scene)
        finally:
            dock.after_call(token)

    def _load_scene(self, scene: str = "living_room") -> dict:
        """Stand the robot at the start point of a room of the house (also the only restart after stop_robot)."""
        if self._carry_state is not None and not self.stopped:
            return {"status": "rejected",
                    "message": "cannot reset the scene while a chocolate box is held; retry the transfer or place the box first"}
        if self._carry_state is not None:
            # After stop_robot the transfer can no longer be retried (motion is refused), so the reset is the only way out:
            # release the held arm joints instead of leaving the session permanently locked.
            end_carry = getattr(self.nao, "end_carry", None)
            if end_carry is not None: end_carry()
            self._carry_state = None
            self._carry_monitor = None
        if scene not in house.ROOMS: raise ValueError(f"unknown room {scene!r}; choose from {sorted(house.ROOMS)}")
        x, y, yaw = house.ROOMS[scene][0]
        released = None
        try:
            stray = getattr(self.nao, "release_stray_box", None)
            if stray is not None and not self._carry_state:
                released = stray(lambda: self.stopped)        # a box left in the hand by an earlier process (#79)
                if not isinstance(released, list): released = None
                if released and any(b.get("kept_in_hand") for b in released):
                    # over the floor it is not let go (#102): carry it home first, the robot is not moved while it holds it
                    self._log({"event": "stray_box_kept_in_hand", "boxes": released})
                    held = self._return_box_from_earlier_process(scene, released)
                    if self._carry_state is not None or held.get("still_in_hand_unlocked"):
                        return self._scene_with_box_in_hand(held)
                    released = None
                    self._held_box_returned = held
                elif released: self._log({"event": "stray_box_released", "boxes": released})
            self.nao.start(x, y, yaw)
            relax = getattr(self.nao, "relax_arms", None)
            if relax is not None and not self.nao.pose()[3]:
                try: relax()                             # the natural standing posture: arms down, not stretched out
                except ValueError as exc: self._log({"event": "relax_arms_skipped", "why": str(exc)[:200]})
        except (RuntimeError, OSError, ConnectionError) as e:
            self._require_process_restart(e)
            raise RuntimeError(self._restart_message()) from e
        self.scene = scene
        self.start_pose = (x, y, yaw)
        self._attach_existing = False
        self._recovery_locked = False
        self.connection_state = "CONNECTED"
        self.cleaning = {"mode": "vacuum", "paused": False, "rooms": [], "cells": 0, "active": False}
        self.posture = "standing"                    # standing | sitting | lying_back | lying_front (motion_library)
        try:
            self.nao.set_brush_mode("off"); self.guard.brush = None
        except (RuntimeError, OSError, ConnectionError) as e:
            self._require_process_restart(e)
            raise RuntimeError(self._restart_message()) from e
        self._reset()
        self._show()
        if (self.sim == "webots" and os.environ.get("ORBIT_CAMERA", "follow").strip().lower() not in ("manual", "free")
                and not getattr(getattr(self, "_vp", None), "free_mode", False)):
            self.camera("follow")                  # display camera tracks the robot's work (ORBIT_CAMERA=manual/free or
                                                   # camera mode 'free': the user's view is left alone)
        out = {"scene": scene, "simulator": self.nao.name, "house_m": list(self.room), "rooms": sorted(house.ROOMS), "pose": self._pose()}
        if released: out["released_box_from_earlier_process"] = released
        returned = getattr(self, "_held_box_returned", None)
        if returned: out["box_from_earlier_process_carried_home"] = returned; self._held_box_returned = None
        self._mem("position", room=out["pose"]["room"], x=out["pose"]["x"], y=out["pose"]["y"], yaw=out["pose"]["yaw_deg"], note=f"start of scene {scene}")
        self._log({"event": "load_scene", **out}); return out

    def _return_box_from_earlier_process(self, scene, found):
        """A box an earlier process left in the right hand over the floor (release_stray_box kept it, fix log #102): the
        session is set up around the robot's CURRENT pose (it is not moved while holding the box), the box is adopted
        (adopt_held_box: re-locked and watched like a box this session lifted) and carried back to its original position on
        its home table (return_chocolate_box), or to a free slot of that table when the position is taken. Nothing is
        teleported. Returns what happened; the carry state stays set when the box could not be put down."""
        b = next(b for b in found if b.get("kept_in_hand"))
        px, py, pyaw, _ = self.nao.pose()
        self.scene, self.start_pose = scene, (px, py, pyaw)
        self._attach_existing, self._recovery_locked, self.connection_state = False, False, "CONNECTED"
        self.posture = "standing"
        self._reset()
        out = {"box": b["box"], "name": b.get("name"), "held_at": b.get("before"), "would_land_on": b.get("would_land_on")}
        try:
            nodes = self.nao._named_root_nodes()
            record = next((r for r in self.nao.chocolate_box_records(nodes, allow_tipped=True) if r["name"] == b.get("name")), None)
            if record is None:
                raise ValueError(f"no house record for {b.get('name')}")
            adopted = self.nao.adopt_held_box(record["node"], lambda: self.stopped)
        except ValueError as exc:
            out.update(status="failed", still_in_hand_unlocked=True,
                       message=f"the {b['box']} is in the hand but cannot be locked for carrying ({exc}); it was not let go "
                               "over the floor and the robot was not moved")
            self._log({"event": "held_box_adopt_failed", **out}); return out
        self._carry_monitor = adopted.pop("monitor")
        self._carry_state = {"record": record, "colour": record["colour"], "from_table": record["initial_table"],
                             "rest_arm": None, "adopted": True}
        out["adopted"] = adopted
        home = record["initial_table"]
        r = self._t_return_chocolate_box(record["colour"], True, home_table=home)
        if r["status"] != "ok" and self._carry_state is not None and not self.stopped:
            # its original position may be taken: any free slot of its home table (the same box, still held)
            r2 = self._t_transfer_chocolate_box(record["colour"], home, home, True, box_name=record["name"])
            out["first_attempt"] = {"status": r["status"], "message": r.get("message")}
            r = r2
        table_now, bx, by, upright = self._box_location(record["node"]) if self._carry_state is None else (None, None, None, None)
        out.update(status=r["status"], message=r.get("message"), placement_error_m=(r.get("data") or {}).get("placement_error_m"),
                   measured_table=table_now, measured_xy=None if bx is None else [round(bx, 4), round(by, 4)],
                   upright=upright, still_held=self._carry_state is not None)
        self._log({"event": "held_box_carried_home" if r["status"] == "ok" else "held_box_return_failed", **out})
        return out

    def _scene_with_box_in_hand(self, held):
        """load_scene when the box from an earlier process could not be put down: the robot stays where it stands and
        keeps holding it (never let go over the floor); a later transfer or return_chocolate_box can finish the job."""
        self._show()
        out = {"scene": self.scene, "simulator": self.nao.name, "house_m": list(self.room), "rooms": sorted(house.ROOMS),
               "pose": self._pose(), "box_from_earlier_process_still_held": held,
               "warning": f"the robot still holds the {held['box']} from an earlier process and was not moved to the start "
                          f"of the scene: {held.get('message')}"}
        self._log({"event": "load_scene_with_box_in_hand", **out}); return out

    def _ensure(self):
        if self.scene is not None:
            return
        if not self._attach_existing:
            self.load_scene(self.default_scene)
            return
        self._attach_existing = False
        x, y, yaw, _fallen = self.nao.pose()
        self.nao.set_brush_mode("off"); self.guard.brush = None
        self.scene = house.room_of(x, y) or self.default_scene
        self.start_pose = (x, y, yaw)
        self.stopped = True
        self._recovery_locked = True
        self.connection_state = "RECOVERY_ATTACHED"
        print("[orbit-mcp] RECOVERY_ATTACHED: preserved current Webots pose; motion remains locked until load_scene",
              file=sys.stderr)

    def _pose(self):
        x, y, yaw, fallen = self.nao.pose()
        return {"x": round(x, 3), "y": round(y, 3), "yaw_deg": round(yaw, 1), "fallen": bool(fallen), "room": house.room_of(x, y)}

    def known_obstacles(self):
        # A sonar echo or camera sighting is a hint, not a map fact: it expires after 30 motions or TRANSIENT_TTL_S seconds
        # (by time too, so a robot that stands still is not trapped behind an old sighting forever).
        now = time.monotonic()
        self.sonar_obs = [o for o in self.sonar_obs if o["expires"] > self.motions and now - o.get("t", now) <= self.TRANSIENT_TTL_S]
        return house.obstacles() + list(self.bumps) + [{k: v for k, v in o.items() if k not in ("expires", "t")} for o in self.sonar_obs]

    TRANSIENT_TTL_S = 120.0

    def _forget_transient(self):
        """A new task starts from the map plus what the sensors see now: old echoes and camera sightings are dropped (the
        camera checks every stride, so a real obstacle is found again before the robot reaches it)."""
        self.sonar_obs = []

    # ---------------------------------------------------------------------------------------------------------- the one path
    def robot_call(self, tool, args=None) -> dict:
        dock = getattr(self, "dock", None)
        if dock is None:
            return self._robot_call(tool, args)
        spec = HUMANOID_TOOLS.get(tool)
        token = dock.before_call(tool, moves=spec is not None and spec.category in ("motion", "macro", "effector"), args=args)
        res = None
        try:
            res = self._robot_call(tool, args)
            return res
        finally:
            dock.after_call(token, res)

    def enable_home_dock(self, auto_return=True, idle_return_s=None, start_level=80.0):
        """Battery, charging lights, idle stepping and the automatic walk back to the home station (home_dock.HomeDock).
        Live Webots sessions only; the MCP server turns it on (ORBIT_HOME_DOCK=0 leaves it off)."""
        from .home_dock import HomeDock
        if getattr(self, "dock", None) is None:
            self.dock = HomeDock(self, auto_return=auto_return, idle_return_s=idle_return_s, start_level=start_level)
        if self.sim == "webots":
            self.dock.start()
        return self.dock

    def _t_dock_status(self):
        dock = getattr(self, "dock", None)
        if dock is None:
            return {"status": "ok", "message": "the home dock behaviour is off in this session",
                    "data": {"enabled": False, "station": {"x": house.HOME_STATION["park"][0], "y": house.HOME_STATION["park"][1],
                                                           "yaw_deg": house.HOME_STATION["yaw"]}}}
        data = dock.status()
        return {"status": "ok", "message": f"{data['state']}, battery {data['battery_pct']} %", "data": {"enabled": True, **data}}

    def _robot_call(self, tool, args=None) -> dict:
        args = {} if args is None else args
        call = {"tool": tool, "args": args}
        self._call_t0 = time.monotonic()           # wall time of the call, logged with its result (dashboard)
        self.view_focus = None                     # display camera: a new call starts in the walking view
        self.calls["total"] += 1
        if self.calls["total"] > self.max_calls:
            return self._finish(call, {"status": "rejected", "message": f"call budget of {self.max_calls} for this scene is used up; load_scene starts a new one"})
        # Connection health + safety ordering: the stop-latch and argument validation must fire even if the backend is gone,
        # but a real connection loss must still surface as a clean {status:error} (never an exception) for calls that would proceed.
        conn_err = None
        fallen = False
        if self.restart_required:
            conn_err = RuntimeError(self._restart_message())
        else:
            try:
                self._refresh_webots_owner()
                if self.restart_required:
                    raise RuntimeError(self._restart_message())
                self._ensure()
                fallen = self._pose()["fallen"]
            except (RuntimeError, OSError, ConnectionError) as e:
                if self.sim == "webots":
                    self._require_process_restart(e)
                    conn_err = RuntimeError(self._restart_message())
                else:
                    conn_err = e      # backend unreachable: validate safety first, then report the loss
        errs = validate_humanoid_call(tool, args, self.stopped, fallen, getattr(self, "posture", "standing"))
        if errs: return self._finish(call, {"status": "rejected", "message": "; ".join(errs)})
        if self._carry_state and tool not in {
                "transfer_chocolate_box", "get_pose", "motion_stop_status", "get_joint_positions",
                "describe_view", "look", "detect_objects", "stop_robot"}:
            return self._finish(call, {"status": "rejected",
                                       "message": "a chocolate box is being held; complete or retry its transfer before another action"})
        if conn_err is not None:
            message = str(conn_err) if self.sim == "webots" else f"the robot connection was lost ({conn_err})"
            return self._finish(call, {"status": "error", "message": message,
                                       "recovery_required": self.restart_required, "retry_safe": False})
        shots = self._experiment_camera(tool, args)
        if HUMANOID_TOOLS[tool].category in ("motion", "macro", "effector"):
            # the on-screen status describes THIS call while it runs (it used to show the previous task until the end)
            self._dbg["task"] = {"tool": tool, "args": dict(args), "status": "running", "message": ""}
            self._dbg["plan"] = []                     # a finished plan's progress line belongs to the previous task
            # ... and so do its walk target and route: the overlay showed "task: transfer ... from_table 4, to_table 1"
            # beside "target: table 2" (the previous transfer's destination) until this call's first walk set a new one.
            self._dbg.update(target=None, route=[], next=None)
            self._show()
            if self.sim == "webots": self._live_session_status(force=True)
        if shots:
            self._shoot(shots, "before", args)
            if os.environ.get("ORBIT_EXPERIMENT_VIDEO", "").strip() in ("1", "true", "yes"):
                try: shots.start_video(shots.task_id)
                except Exception as exc:               # evidence capture must never break the robot task
                    self._log({"event": "experiment_video_error", "error": f"{type(exc).__name__}: {exc}"[:200]})
        try:
            execute = lambda: getattr(self, "_t_" + tool)(**args)
            if HUMANOID_TOOLS[tool].category in ("motion", "macro", "effector", "safety"):
                res = self.command_activity(execute)
            else:
                res = execute()
        except (RuntimeError, OSError, ConnectionError) as e:
            if self.sim == "webots":
                self._require_process_restart(e)
                res = {"status": "error", "message": self._restart_message(),
                       "recovery_required": True, "retry_safe": False}
            else:
                res = {"status": "error", "message": str(e)}
        if HUMANOID_TOOLS[tool].category in ("motion", "macro", "effector"):
            self._dbg["task"] = {"tool": tool, "args": dict(args), "status": res["status"], "message": str(res.get("message", ""))[:200]}
            self.last_task = {"tool": tool, "args": dict(args), "status": res["status"], "goal": res.get("goal"), "data": res.get("data")}
            if tool not in ("walk_forward", "walk_backward", "turn", "side_step", "wave"):       # whole tasks, not single motions
                self.tasks.append({"tool": tool, "status": res["status"], "verified": self._verify(self.last_task)["passed"]})
        if shots:
            self._shoot(shots, "after_" + str(res.get("status")), args, note=str(res.get("message", ""))[:160])
            try:
                video = shots.stop_video(res.get("status"))
                if video: self._log({"event": "experiment_video", **video})
            except Exception as exc:
                self._log({"event": "experiment_video_error", "error": f"{type(exc).__name__}: {exc}"[:200]})
        return self._finish(call, res)

    def _experiment_camera(self, tool, args):
        """With ORBIT_EXPERIMENT_SHOTS=<experiment id> set on a live Webots session, every physical task (macro or effector
        tool) is photographed before, during (stage events) and after; single motions and read-only tools are not."""
        exp = os.environ.get("ORBIT_EXPERIMENT_SHOTS", "").strip()
        if not exp or self.sim != "webots" or HUMANOID_TOOLS[tool].category not in ("macro", "effector"):
            return None
        cam = getattr(self, "_exp_cam", None)
        if cam is None:
            try:
                from .experiment_shots import ExperimentCamera
                cam = self._exp_cam = ExperimentCamera(self, exp)
            except Exception as exc:
                self._log({"event": "experiment_shots_unavailable", "error": f"{type(exc).__name__}: {exc}"[:200]})
                return None
        self._exp_task = getattr(self, "_exp_task", 0) + 1
        detail = "_".join(str(args[k]) for k in ("colour", "from_table", "to_table", "room", "target") if args.get(k) is not None)
        cam.attach(f"T{self._exp_task:03d}_{tool}" + (f"_{detail}" if detail else ""))
        return cam

    def _shoot(self, cam, stage, args, note=None):
        table = next((args.get(k) for k in ("from_table", "table") if isinstance(args.get(k), int)), None)
        if stage.startswith("after") and isinstance(args.get("to_table"), int):
            table = args["to_table"]
        try:
            self._show()                               # the on-screen status text must describe this task, not the last
            cam.shot(cam.task_id, stage, table=table, note=note)
        except Exception as exc:                       # evidence capture must never break the robot task
            self._log({"event": "experiment_shot_error", "stage": stage, "error": f"{type(exc).__name__}: {exc}"[:200]})

    def _stage(self, name, **info):
        """Optional observer of key task moments (experiment screenshots). Never changes or stops the task."""
        if info.get("table") is not None and info.get("focus"):
            self.view_focus = tuple(info["focus"][:2])  # display camera frames the robot's work at this table
        hook = getattr(self, "stage_hook", None)
        if hook is None: return
        try:
            hook(name, info)
        except Exception as exc:                        # evidence capture must never break the robot task
            self._log({"event": "stage_hook_error", "stage": name, "error": f"{type(exc).__name__}: {exc}"[:200]})

    def _publish_motion_progress(self, motion, result):
        pose = result.get("data")
        if isinstance(pose, dict) and pose.get("room") and pose.get("room") != getattr(self, "_stage_room", None):
            if getattr(self, "_stage_room", None) is not None:
                self._stage("entered_room", room=pose["room"], focus=[pose.get("x"), pose.get("y")])
            self._stage_room = pose["room"]
        self._log({"event": "motion", "motion": motion, "status": result["status"],
                   "message": str(result.get("message", ""))[:240],
                   "pose": pose if isinstance(pose, dict) else None,
                   "target": self._dbg.get("target"), "next_waypoint": self._dbg.get("next"),
                   "motions_completed": self.motions, "cleaning_active": bool(self.cleaning.get("active")),
                   "cleaning_cells": self.cleaning.get("cells", 0)})
        callback = self._task_progress_callback
        if callback is not None:
            callback({"phase": "motion", "motion": motion, "status": result["status"],
                      "pose": result.get("data"), "motions_completed": self.motions,
                      "target": self._dbg.get("target"), "next": self._dbg.get("next"),
                      "cleaning_active": bool(self.cleaning.get("active")),
                      "cleaning_cells": self.cleaning.get("cells", 0),
                      "cleaning_rooms_completed": len(self.cleaning.get("swept", []))})
        return result

    def _motion(self, motion, smooth=False, clearance_overrides=None, reach_overrides=None) -> dict:
        """One motion: guard, obstacle sonar, play, read the pose back, check the result (turn angle, progress), log the accuracy."""
        if self.stopped:
            return self._publish_motion_progress(
                motion, {"status": "cancelled", "message": "motion cancelled at a safe boundary", "data": self._pose()})
        before = self._pose()
        why = self.guard.check(motion, (before["x"], before["y"], before["yaw_deg"]), self.room,
                               self.known_obstacles(), self.zones, clearance_overrides, reach_overrides)
        if not why and motion in ("forward", "forward_long"): why = self._vision_check(before) or self._sonar_check(before)
        if why:
            self.last_veto = why
            return self._publish_motion_progress(
                motion, {"status": "vetoed", "message": f"safety guard: {why}", "data": before})
        if smooth:
            try:
                result = self.nao.play_smooth(motion, lambda: self.stopped)
            except ValueError as exc:
                return self._publish_motion_progress(motion, {"status": "rejected", "message": str(exc), "data": before})
            if result["status"] != "ok":
                return self._publish_motion_progress(motion, result)
        else:
            self.nao.play(motion)
        after = self._pose()
        if after["fallen"]:
            return self._publish_motion_progress(
                motion, {"status": "failed", "message": f"{motion}: the robot fell (call stand_up)", "data": after})
        rec = self._record(motion, before, after)
        self.motions += 1; self.distance += math.hypot(after["x"] - before["x"], after["y"] - before["y"])
        self._mark_coverage(before, after)
        carry_monitor = getattr(self, "_carry_monitor", None)
        if carry_monitor is not None:
            reason = carry_monitor()
            if reason:
                return self._publish_motion_progress(
                    motion, {"status": "failed", "message": reason, "data": after})
        if motion in TURN_DEG and rec["error_deg"] > abs(TURN_DEG[motion]) / 2:
            return self._publish_motion_progress(
                motion, {"status": "failed", "message": f"{motion}: turned {rec['measured_deg']} degrees instead of {TURN_DEG[motion]}", "data": after})
        if motion in REACH and rec["moved_m"] < 0.02:
            self._note_bump(before, motion)
            return self._publish_motion_progress(
                motion, {"status": "failed", "message": f"{motion}: no progress (blocked)", "data": after})
        return self._publish_motion_progress(motion, {"status": "ok", "message": motion, "data": after})

    # ---------------------------------------------------------------------------------------------------------- sensing and checks
    def _ray(self, x, y, bearing_deg, max_d=2.5):
        """Distance along a ray to the nearest wall, furniture or bumped obstacle of the believed map: (metres, label) or (None, None)."""
        c, s = math.cos(math.radians(bearing_deg)), math.sin(math.radians(bearing_deg)); boxes = self.known_obstacles()
        for k in range(1, int(max_d / 0.05) + 1):
            d = k * 0.05; px, py = x + d * c, y + d * s
            for o in boxes:
                if abs(px - o["x"]) <= o["sx"] / 2 and abs(py - o["y"]) <= o["sy"] / 2: return d, o["label"]
        return None, None

    def _sonar_check(self, pose):
        """The sonar sees something close ahead that the map does not explain: remember it as an obstacle and refuse the step."""
        try: sides = self.nao.sonar_sides()
        except Exception: sides = None
        if not isinstance(sides, dict):                                                 # a backend that only reports the nearest echo
            sides = {"ahead": self.nao.sonar() if hasattr(self.nao, "sonar") else None}
        unexplained = {}
        for side, d in sides.items():
            if d is None or d >= SONAR_STOP: continue
            lo, hi = SONAR_FIELD_DEG.get(side, SONAR_FIELD_DEG["ahead"])
            # each sonar's beam is wide: a wall, door jamb or furniture anywhere in ITS field answers too (fix log #102)
            cone = [self._ray(pose["x"], pose["y"], pose["yaw_deg"] + a)[0] for a in range(lo, hi + 1, 5)]
            if any(e is not None and e <= d + 0.3 for e in cone): continue               # the map explains it: the guard already judged it
            unexplained[side] = d
        if not unexplained: return None
        d = min(unexplained.values())
        v = self.last_vision
        if v and v["motion"] == self.motions and v["obstacle"] is None and v["clear_m"] >= d + 0.15:
            # The camera looked down the same corridor from this pose a moment ago and saw open floor past the echo: the
            # wide sonar beam answered from something beside the path (live: the coffee table). Counted, not hidden.
            self.dismissed_echoes += 1
            return None
        # only one sonar answers: the echo lies in its field, so it is remembered along that sonar's axis, not straight ahead
        off = {"left": SONAR_MOUNT_YAW_DEG, "right": -SONAR_MOUNT_YAW_DEG}.get(next(iter(unexplained)), 0.0) if len(unexplained) == 1 else 0.0
        yaw = math.radians(pose["yaw_deg"] + off)
        ex, ey = pose["x"] + (d + 0.1) * math.cos(yaw), pose["y"] + (d + 0.1) * math.sin(yaw)
        for x1, y1, x2, y2 in house.WALLS:                                              # an echo beside a mapped wall or door jamb is the wall, not a new obstacle
            px, py = min(max(ex, min(x1, x2)), max(x1, x2)), min(max(ey, min(y1, y2)), max(y1, y2))
            if math.hypot(ex - px, ey - py) <= 0.65: return None
        # a sonar gives a distance, not a bearing: the echo may come from anywhere in the cone, so the remembered obstacle
        # spans the cone's width at that distance (0.3 m to SONAR_OBS_MAX_W), not a 0.3 m square straight ahead
        w = round(min(SONAR_OBS_MAX_W, max(0.3, 2 * d * math.tan(math.radians(SONAR_HALF_CONE_DEG)) + 0.1)), 2)   # capped: a far echo must not close a corridor
        ob = {"label": "unknown obstacle (sonar)", "x": round(ex, 2), "y": round(ey, 2), "sx": w, "sy": w}
        self.sonar_obs.append({**ob, "expires": self.motions + 30, "t": time.monotonic()}); self.detections.append({**ob, "distance_m": round(d, 2)}); del self.detections[:-20]
        self._mem("obstacle", label=ob["label"], room=house.room_of(ob["x"], ob["y"]), x=ob["x"], y=ob["y"], note=f"sonar echo at {round(d, 2)} m")
        return f"obstacle detected {d:.2f} m ahead at ({ob['x']}, {ob['y']}) that is not on the map"

    VISION_MERGE_M = 0.3                        # a detection this close to a remembered camera obstacle is the same one
    BRUSH_AHEAD_M, BRUSH_HALF_LEN_M, BRUSH_HALF_WIDTH_M = BRUSH_D, BRUSH_HALF_LEN, BRUSH_HALF_W

    def _brush_footprint(self, pose):
        """The deployed cleaning brush is part of the robot and sits right in the floor camera's view (live sweep
        2026-12-04: every cleaning tool was vetoed by 'an obstacle 0.16-0.28 m ahead', which was the brush itself).
        While it is out, its plate (plus 5 cm) counts as explained floor: an axis-aligned box around the rotated plate."""
        if getattr(self.nao, "brush_mode", "off") in (None, "off"):
            return []
        a = math.radians(pose["yaw_deg"])
        cx, cy = pose["x"] + self.BRUSH_AHEAD_M * math.cos(a), pose["y"] + self.BRUSH_AHEAD_M * math.sin(a)
        hl, hw = self.BRUSH_HALF_LEN_M + 0.05, self.BRUSH_HALF_WIDTH_M + 0.05
        ex = abs(hl * math.cos(a)) + abs(hw * math.sin(a))
        ey = abs(hl * math.sin(a)) + abs(hw * math.cos(a))
        return [{"label": "cleaning brush (robot)", "x": round(cx, 3), "y": round(cy, 3), "sx": round(2 * ex, 3), "sy": round(2 * ey, 3)}]

    def _vision_check(self, pose):
        """Look at the floor ahead with the lower head camera before a stride. Something standing in the walking corridor
        that the map does not explain becomes a (temporary) obstacle and the step is refused, so the walk replans around
        it. Off while carrying a box (the hand and the box are in view) and in the kinematic test double (no camera)."""
        if not self.vision_nav or self._carry_state is not None or not hasattr(self.nao, "floor_frame"):
            return None
        frame = self.nao.floor_frame()
        if frame is None: return None
        from . import vision_nav
        image, width, height, fov, cam_pos, cam_R = frame
        known = self.known_obstacles() + self._brush_footprint(pose)
        result = vision_nav.scan(image, width, height, fov, cam_pos, cam_R, (pose["x"], pose["y"], pose["yaw_deg"]),
                                 known, house.WALLS, self.room, house.floor_material)
        self.vision_frames += 1
        self.last_vision = {"clear_m": result["clear_m"], "floor_blocks": result["floor_blocks"], "outliers": result["outliers"],
                            "obstacle": result["obstacle"], "motion": self.motions}
        ob = result["obstacle"]
        if ob is None: return None
        debug_dir = os.environ.get("ORBIT_VISION_DEBUG")
        if debug_dir:                                                # keep the frame that caused a veto, for review
            try:
                os.makedirs(debug_dir, exist_ok=True)
                stem = os.path.join(debug_dir, f"veto_{self.motions:05d}")
                with open(stem + ".bgra", "wb") as fh: fh.write(bytes(image))
                with open(stem + ".json", "w", encoding="utf-8") as fh:
                    json.dump({"width": width, "height": height, "fov": fov, "cam_pos": list(cam_pos), "cam_R": list(cam_R),
                               "pose": pose, "obstacle": ob, "outliers": result["outliers"]}, fh, default=str)
            except OSError:
                pass
        if any(o["label"] == "unknown obstacle (camera)" and math.hypot(o["x"] - ob["x"], o["y"] - ob["y"]) <= self.VISION_MERGE_M
               for o in self.sonar_obs):
            return None                                              # already on the map: the planner routes around it
        found = {"label": "unknown obstacle (camera)", "x": ob["x"], "y": ob["y"], "sx": 0.3, "sy": 0.3}
        self.sonar_obs.append({**found, "expires": self.motions + 30, "t": time.monotonic()})
        self.detections.append({**found, "distance_m": ob["distance_m"]}); del self.detections[:-20]
        self._mem("obstacle", label=found["label"], room=house.room_of(found["x"], found["y"]), x=found["x"], y=found["y"],
                  note=f"camera: {ob['blocks']} blocks at {ob['distance_m']} m")
        return f"camera sees an obstacle {ob['distance_m']:.2f} m ahead at ({ob['x']}, {ob['y']}) that is not on the map"

    def _record(self, motion, before, after):
        if motion in TURN_DEG:
            got = _wrap(after["yaw_deg"] - before["yaw_deg"])
            rec = {"motion": motion, "expected_deg": TURN_DEG[motion], "measured_deg": round(got, 1), "error_deg": round(abs(_wrap(got - TURN_DEG[motion])), 1)}
        elif motion in REACH:
            rec = {"motion": motion, "moved_m": round(math.hypot(after["x"] - before["x"], after["y"] - before["y"]), 3),
                   "heading_drift_deg": round(abs(_wrap(after["yaw_deg"] - before["yaw_deg"])), 1)}
        else: return {}
        self.accuracy.append(rec); del self.accuracy[:-200]
        return rec

    def accuracy_report(self):
        turns = [r for r in self.accuracy if "error_deg" in r]; walks = [r for r in self.accuracy if "moved_m" in r]
        out = {"samples": len(self.accuracy), "kinematic_fallbacks": getattr(self.nao, "fallbacks", 0)}
        if turns:
            errs = [r["error_deg"] for r in turns]
            out["turning"] = {"count": len(turns), "mean_error_deg": round(sum(errs) / len(errs), 1), "max_error_deg": max(errs), "tolerance_deg": TURN_TOL,
                              "pass": sum(errs) / len(errs) <= TURN_TOL}
        if walks:
            mv, dr = [r["moved_m"] for r in walks], [r["heading_drift_deg"] for r in walks]
            out["walking"] = {"count": len(walks), "mean_moved_m": round(sum(mv) / len(mv), 3), "min_moved_m": min(mv), "max_moved_m": max(mv),
                              "mean_heading_drift_deg": round(sum(dr) / len(dr), 1), "tolerance_deg": DRIFT_TOL, "pass": sum(dr) / len(dr) <= DRIFT_TOL}
        out["pass"] = None if not (turns or walks) else all(out[k]["pass"] for k in ("turning", "walking") if k in out)
        return out

    def _t_scan_obstacles(self):
        p = self._pose(); rays = []
        for rel in (-90, -45, 0, 45, 90):
            d, what = self._ray(p["x"], p["y"], p["yaw_deg"] + rel)
            rays.append({"bearing_deg": rel, "distance_m": d, "what": what})                # left positive; None = nothing within 2.5 m
        sonar = self.nao.sonar() if hasattr(self.nao, "sonar") else None
        near = [r for r in rays if r["distance_m"] is not None]
        data = {"rays": rays, "sonar_ahead_m": None if sonar is None else round(sonar, 2), "nearest": min(near, key=lambda r: r["distance_m"]) if near else None,
                "unmapped_detections": list(self.detections), "source": "house map + bumps (rays), live sonar ahead"}
        return {"status": "ok", "message": "obstacle scan (distances from the robot's centre)", "data": data}

    def _t_patrol_rooms(self, rooms=None, stop_at_start=False):
        """Safely visit selected rooms, scan each room, and optionally return to the patrol start."""
        selected = [rooms] if isinstance(rooms, str) else list(rooms or sorted(house.ROOMS))
        unknown = [room for room in selected if room not in house.ROOMS]
        if unknown:
            return {"status": "rejected", "message": "unknown patrol room(s): " + ", ".join(sorted(set(unknown)))}
        if len(selected) > 4:
            return {"status": "rejected", "message": "patrol_rooms supports at most 4 rooms"}
        start = self._pose()
        visited, observations, failures = [], [], []
        for room in dict.fromkeys(selected):
            move = self._t_go_to_room(room)
            if move["status"] != "ok":
                failures.append({"room": room, "status": move["status"], "message": move["message"]})
                break
            visited.append(room)
            observations.append({"room": room, "pose": self._pose(), "scan": self._t_scan_obstacles()["data"]})
        returned = True
        if stop_at_start:
            ret = self._walk_path((start["x"], start["y"]), "the patrol start")
            returned = ret["status"] == "ok"
            if not returned:
                failures.append({"room": "start", "status": ret["status"], "message": ret["message"]})
        status = "ok" if not failures else "failed"
        return {"status": status, "message": f"patrolled {len(visited)} room(s)",
                "data": {"visited": visited, "observations": observations, "returned_to_start": returned,
                         "failures": failures, "pose": self._pose()}}

    def _t_motion_accuracy(self):
        return {"status": "ok", "message": "walking and turning accuracy of the motions so far", "data": self.accuracy_report()}

    _PLATE = HumanoidGuard(); _PLATE.brush = (BRUSH_D, BRUSH_HALF_LEN, BRUSH_HALF_W)

    def _brush_stands(self, cx, cy, room, boxes, first=False):
        """Places in `room` the robot may stand on to clean the floor point (cx, cy) with the plate clear of walls and furniture:
        facing the point from 8 directions, BRUSH_D away or (beside a wall) up to 0.15 m further back, so the point is still
        under the plate. With first=True: stop at the first one."""
        out = []
        for k in range(8):
            a = math.radians(45 * k)
            for back in self.GAP_FILL_STAND_BACK:
                sx, sy = cx - (BRUSH_D + back) * math.cos(a), cy - (BRUSH_D + back) * math.sin(a)
                if house.room_of(sx, sy) != room: continue
                if any(self.guard._gap(sx, sy, o) < self.CLEAR_TIGHT for o in boxes): continue
                if self._PLATE._plate_gap(sx, sy, a, self.room, boxes, [])[0] < BRUSH_MARGIN: continue
                out.append((sx, sy))
                if first: return out
                break
        return out

    def _free_cells(self):
        """Floor cells (CELL grid) not under furniture that the brush can clean: from a place the robot may stand on, with the
        whole plate clear of walls and furniture (_brush_stands). cell -> room. Computed once per session."""
        if not hasattr(self, "_cells"):
            boxes = house.obstacles(); w, h = self.room; ni, nj = int(w / CELL), int(h / CELL)
            def free(x, y): return not any(abs(x - o["x"]) <= o["sx"] / 2 and abs(y - o["y"]) <= o["sy"] / 2 for o in boxes)
            self._cells = {}
            for i in range(ni):
                for j in range(nj):
                    x, y = (i + 0.5) * CELL, (j + 0.5) * CELL
                    room = house.room_of(x, y)
                    if room and free(x, y) and self._brush_stands(x, y, room, boxes, first=True):
                        self._cells[(i, j)] = room
        return self._cells

    COVERAGE_SAMPLE_M, COVERAGE_SAMPLE_DEG = 0.05, 5.0

    def _mark_coverage(self, before, after):
        """While a cleaning job runs, a floor cell counts as cleaned when its centre passed under the brush plate (0.34 x 0.25 m,
        centred BRUSH_D ahead): the plate is swept from the pose before the motion to the pose after it, through the turn
        as well, in steps of at most 5 cm and 5 degrees. (Until 2026-12-04 a 0.25 m disc around the plate centre was
        counted, twice the plate's real width.)"""
        if not self.cleaning["active"] or self.cleaning["paused"]: return
        cells = self._free_cells()
        y0, turn = math.radians(before["yaw_deg"]), math.radians(_wrap(after["yaw_deg"] - before["yaw_deg"]))
        dist = math.hypot(after["x"] - before["x"], after["y"] - before["y"])
        n = max(1, int(math.ceil(max(dist / self.COVERAGE_SAMPLE_M, abs(math.degrees(turn)) / self.COVERAGE_SAMPLE_DEG))))
        reach = math.hypot(BRUSH_HALF_LEN, BRUSH_HALF_W)
        for k in range(n + 1):
            t = k / n; yaw = y0 + turn * t; c, sn = math.cos(yaw), math.sin(yaw)
            bx = before["x"] + (after["x"] - before["x"]) * t + BRUSH_D * c
            by = before["y"] + (after["y"] - before["y"]) * t + BRUSH_D * sn
            for i in range(int((bx - reach) / CELL), int((bx + reach) / CELL) + 1):
                for j in range(int((by - reach) / CELL), int((by + reach) / CELL) + 1):
                    if (i, j) in self.covered or (i, j) not in cells: continue
                    dx, dy = (i + 0.5) * CELL - bx, (j + 0.5) * CELL - by
                    if abs(dx * c + dy * sn) <= BRUSH_HALF_LEN and abs(-dx * sn + dy * c) <= BRUSH_HALF_W:
                        self.covered.add((i, j))

    def coverage_report(self, pattern="full"):
        cells = self._free_cells(); out = {}; need = COVERAGE_OK[pattern]
        for room in house.ROOMS:
            total = [c for c, r in cells.items() if r == room]; done = [c for c in total if c in self.covered]
            out[room] = {"covered": round(len(done) / len(total), 3) if total else None, "ok": bool(total) and len(done) / len(total) >= need}
        allc = len(cells)
        return {"rooms": out, "house_covered": round(len(self.covered) / allc, 3) if allc else None, "required_per_room": need}

    def brush_check(self):
        p = self._pose(); yaw = math.radians(p["yaw_deg"]); exp = (p["x"] + BRUSH_D * math.cos(yaw), p["y"] + BRUSH_D * math.sin(yaw))
        got = self.nao.brush_pos() if hasattr(self.nao, "brush_pos") else None
        if got is None: return {"expected_xy": [round(v, 3) for v in exp], "measured_xy": None, "ok": False, "detail": "no brush in this simulator world"}
        err = math.hypot(got[0] - exp[0], got[1] - exp[1])
        return {"expected_xy": [round(v, 3) for v in exp], "measured_xy": [round(v, 3) for v in got], "error_m": round(err, 3), "tolerance_m": BRUSH_TOL, "ok": err <= BRUSH_TOL}

    def _t_verify_cleaning(self):
        b, cov = self.brush_check(), self.coverage_report()
        ok = b["ok"] and cov["house_covered"] is not None
        return {"status": "ok", "message": "brush position and cleaning coverage", "data": {"brush": b, "coverage": cov, "brush_ok": ok}}

    def _t_verify_task(self):
        """Check the outcome of the last motion/macro against what the robot reports, not against the tool's own status."""
        if self.last_task is None: return {"status": "rejected", "message": "no task has been run yet"}
        v = self._verify(self.last_task)
        return {"status": "ok", "message": f"task {v['task']} {'verified' if v['passed'] else 'NOT verified'}", "data": v}

    def _verify(self, t):
        p = self._pose(); checks = [{"check": "tool reported ok", "ok": t["status"] == "ok", "detail": t["status"]}, {"check": "robot upright", "ok": not p["fallen"], "detail": p["fallen"]}]
        if t["tool"] == "test_grasp":
            checks.append({"check": "independent grasp verification", "ok": False,
                           "detail": "the temporary test prop was removed; refer to the recorded contact and lift measurements"})
        if t["tool"] == "reach_point" and t["status"] == "ok" and self.sim == "webots":
            try:
                target = [t["args"][axis] for axis in ("x", "y", "z")]
                error = math.dist(self.nao._right_grasp_center(), target)
                checks.append({"check": "right hand at target", "ok": error <= 0.02,
                               "detail": f"{error:.3f} m from target"})
            except ValueError as exc:
                checks.append({"check": "right hand at target", "ok": False, "detail": str(exc)})
        if t.get("goal"):
            gx, gy, tol = t["goal"]; d = math.hypot(p["x"] - gx, p["y"] - gy)
            checks.append({"check": "at the goal", "ok": d <= tol, "detail": f"{d:.2f} m from ({gx:.2f}, {gy:.2f}), tolerance {tol} m"})
        if t["tool"] == "tour_house":
            visited = set((t.get("data") or {}).get("visited", [])); complete = visited == set(house.ROOMS)
            checks.append({"check": "every room visited", "ok": complete, "detail": sorted(visited)})
            if t["args"].get("finish", "stay") == "start" and self.start_pose is not None:
                d = math.hypot(p["x"] - self.start_pose[0], p["y"] - self.start_pose[1])
                checks.append({"check": "returned to start", "ok": d <= 0.6, "detail": f"{d:.2f} m from start"})
        if t["tool"] == "join_tv_watching":
            spot = (1.6, 1.65)
            distance = math.hypot(p["x"] - spot[0], p["y"] - spot[1])
            tv = next(item for item in house.ITEMS if item["label"] == "television")
            bearing = abs(_wrap(math.degrees(math.atan2(tv["y"] - p["y"], tv["x"] - p["x"])) - p["yaw_deg"]))
            checks.extend((
                {"check": "at the safe sofa-side viewing spot", "ok": distance <= 0.6, "detail": f"{distance:.2f} m from the target"},
                {"check": "facing the television", "ok": bearing <= 18, "detail": f"{bearing:.1f} degree bearing error"},
            ))
        if t["tool"] == "turn_to_object":
            item = next(item for item in house.ITEMS if item["label"] == t["args"]["name"])
            bearing = abs(_wrap(math.degrees(math.atan2(item["y"] - p["y"], item["x"] - p["x"])) - p["yaw_deg"]))
            checks.append({"check": f"facing {item['label']}", "ok": bearing <= 18, "detail": f"{bearing:.1f} degree bearing error"})
        if t["tool"] in ("clean_house", "clean_room"):
            pat = t["args"].get("pattern", "full")
            cov = self.coverage_report(pat); bad = [r for r, v in cov["rooms"].items() if not v["ok"]]
            if t["tool"] == "clean_room":
                room = t["args"]["room"]
                bad = [room] if not cov["rooms"][room]["ok"] else []
                checks.append({"check": f"in the {room}", "ok": p["room"] == room, "detail": p["room"]})
            target = f"the {t['args']['room']}" if t["tool"] == "clean_room" else "every room"
            checks.append({"check": f"{target} at least {int(COVERAGE_OK[pat] * 100)}% covered ({pat} sweep)",
                           "ok": not bad, "detail": {r: v["covered"] for r, v in cov["rooms"].items()}})
        if t["tool"] == "run_plan" and self.last_plan:
            miss = [s["do"] for s in self.last_plan["steps"] if not s["met"]]
            checks.append({"check": "every planned step met its completion condition", "ok": not miss, "detail": miss or f"{len(self.last_plan['steps'])} step(s)"})
        if t["tool"] in ("clean", "clean_room", "clean_house", "clean_corners", "clean_direction"):
            b = self.brush_check(); checks.append({"check": "brush in place", "ok": b["ok"], "detail": b.get("error_m", b.get("detail"))})
        passed = all(c["ok"] for c in checks)
        return {"task": t["tool"], "passed": passed, "checks": checks}

    def metrics(self) -> dict:
        """Numbers for benchmarking a session: task success, distance, time, cleaned area and coverage, collisions, replans."""
        cells = self._free_cells(); done = len(self.covered); n = len(self.tasks); ok = sum(1 for t in self.tasks if t["status"] == "ok" and t["verified"])
        acc = self.accuracy_report()
        return {"scenario": self.scene, "simulator": self.nao.name, "tasks": n, "tasks_verified": ok, "success_rate": round(ok / n, 3) if n else None,
                "calls": self.calls["total"], "calls_ok": self.calls["ok"], "motions": self.motions, "distance_m": round(self.distance, 2),
                "wall_time_s": round(time.time() - self.t0, 2), "cleaned_area_m2": round(done * CELL * CELL, 2),
                "coverage_pct": round(100 * done / len(cells), 1) if cells else 0.0, "collisions": self.collisions, "sonar_detections": len(self.detections),
                "vetoes": self.calls["vetoed"], "replans": self.replans, "turn_error_deg": acc.get("turning", {}).get("mean_error_deg"),
                "heading_drift_deg": acc.get("walking", {}).get("mean_heading_drift_deg"), "fallbacks": acc["kinematic_fallbacks"]}

    def export_csv(self, path, **extra) -> str:
        """Append one metrics row to a CSV file (header written once); `extra` columns such as model or run id come first."""
        row = {**extra, **self.metrics()}
        exists = os.path.exists(path) and os.path.getsize(path) > 0
        import csv
        with open(path, "a", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=list(row)); 
            if not exists: w.writeheader()
            w.writerow(row)
        return path

    def _note_bump(self, pose, motion):
        self.collisions += 1
        f, l = REACH[motion]; n = math.hypot(f, l); yaw = math.radians(pose["yaw_deg"])
        dx, dy = (f * math.cos(yaw) - l * math.sin(yaw)) / n, (f * math.sin(yaw) + l * math.cos(yaw)) / n
        x, y = pose["x"] + 0.3 * dx, pose["y"] + 0.3 * dy
        self.bumps.append({"label": "unknown obstacle (bump)", "x": round(x, 2), "y": round(y, 2), "sx": 0.2, "sy": 0.2})
        self._mem("obstacle", label="unknown obstacle (bump)", room=house.room_of(x, y), x=x, y=y, note=f"blocked {motion}")
    def _repeat(self, motion, steps):
        r = None
        for i in range(steps):
            r = self._motion(motion)
            if r["status"] != "ok": r["message"] = f"step {i + 1} of {steps}: {r['message']}"; return r
        return {"status": "ok", "message": f"{motion} x{steps}", "data": r["data"]}

    def _t_walk_forward(self, steps): return self._repeat("forward", steps)
    def _t_walk_backward(self, steps): return self._repeat("backward", steps)
    def _t_side_step(self, direction): return self._motion("side_" + direction)
    def _t_turn(self, direction, degrees):
        return self._motion("turn_left_180" if degrees == 180 else f"turn_{direction}_{degrees}")
    def _t_wave(self): return self._motion("wave")
    def _t_smooth_motion(self, motion, experimental):
        if self.sim != "webots":
            return {"status": "rejected", "message": "smooth motion requires Webots; fake motion does not model joints"}
        if motion == "wave":
            p = self._pose()
            if any(self.guard._gap(p["x"], p["y"], box) < 0.6 for box in self._boxes()):
                return {"status": "vetoed", "message": "smooth wave requires 0.6 m clearance from mapped obstacles and no-go zones"}
        return self._motion(motion, smooth=True)
    def _t_move_joints(self, targets, duration_s, experimental):
        if self.sim != "webots":
            return {"status": "rejected", "message": "joint trajectories require Webots; fake motion does not model joints"}
        p = self._pose()
        if any(self.guard._gap(p["x"], p["y"], box) < 0.6 for box in self._boxes()):
            return {"status": "vetoed", "message": "joint trajectory requires 0.6 m clearance from mapped obstacles and no-go zones"}
        try:
            return self.nao.move_joints(targets, duration_s, lambda: self.stopped)
        except ValueError as exc:
            return {"status": "rejected", "message": str(exc)}
    def _t_reach_point(self, x, y, z, experimental, protect_object=None):
        if self.sim != "webots":
            return {"status": "rejected", "message": "reaching requires Webots joint and wrist feedback"}
        p = self._pose()
        if any(self.guard._gap(p["x"], p["y"], box) < 0.6 for box in self._boxes()):
            return {"status": "vetoed", "message": "reaching requires 0.6 m clearance from mapped obstacles and no-go zones"}
        try:
            monitor = self.nao.protect_object(protect_object) if protect_object else None
            return self.nao.reach_point((x, y, z), lambda: self.stopped, monitor=monitor)
        except ValueError as exc:
            return {"status": "rejected", "message": str(exc)}
    def _t_test_grasp(self, experimental):
        if self.sim != "webots":
            return {"status": "rejected", "message": "grasp testing requires Webots physics"}
        p = self._pose()
        if any(self.guard._gap(p["x"], p["y"], box) < 0.6 for box in self._boxes()):
            return {"status": "vetoed", "message": "grasp testing requires 0.6 m clearance from mapped obstacles and no-go zones"}
        try:
            return self.nao.test_grasp(lambda: self.stopped)
        except ValueError as exc:
            return {"status": "rejected", "message": str(exc)}
    def _t_transfer_chocolate_box(self, colour, from_table, to_table, experimental, spot=None, box_name=None):
        if self.sim != "webots":
            return {"status": "rejected", "message": "chocolate-box transfer requires Webots physics"}
        self.nao.last_manipulation_contact = None
        try: before = {o["name"] for o in self._off_table_boxes()}
        except ValueError: before = None
        result = self._transfer_chocolate_box(colour, from_table, to_table, spot_override=spot, box_name=box_name)
        contact = self.nao.last_manipulation_contact
        if result["status"] != "ok" and contact is not None:
            result["data"] = {**(result.get("data") or {}), "contact": contact}
        # automatic drop detection (fix log #102): any box that is newly off its table (other than the one held) is reported
        if before is not None:
            try: after = self._off_table_boxes()
            except ValueError: after = []
            dropped = [o for o in after if o["name"] not in before and o["where"] != "held in the robot's hand"]
            if dropped:
                self._log({"event": "box_dropped", "tool": "transfer_chocolate_box", "boxes": dropped})
                note = "; ".join(f"the {o['object']} is now {o['where']} at ({o['xyz'][0]}, {o['xyz'][1]})" for o in dropped)
                result = {**result, "data": {**(result.get("data") or {}), "dropped_boxes": dropped}}
                if result["status"] == "ok":
                    result = {**result, "status": "failed", "message": f"{result['message']}, but {note}"}
                else:
                    result = {**result, "message": f"{result['message']}; {note}"}
        return result

    # object-location memory ---------------------------------------------------------------------------------------------
    def _object_memory(self):
        """The robot memory's object table; a private in-process store when memory is off, so a session still remembers."""
        if self.memory is not None and hasattr(self.memory, "object_record"):
            return self.memory
        if getattr(self, "_private_object_memory", None) is None:
            from .nao_memory import NaoMemory
            self._private_object_memory = NaoMemory(":memory:")
        return self._private_object_memory

    def _box_location(self, node, nodes=None):
        """Measured (table number or None, x, y, upright) of a chocolate box: read from the simulator, never assumed."""
        x, y, z = self.nao._box_center(node)
        nodes = nodes or self.nao._named_root_nodes()
        for number in range(1, len(house.TABLES) + 1):
            item, _ = self.nao.table_node(number, nodes)
            sx, sy = house.box_world_size(item)
            if (abs(x - item["x"]) + sx / 2 <= item["sx"] / 2 + 0.005 and abs(y - item["y"]) + sy / 2 <= item["sy"] / 2 + 0.005
                    and abs(z - house.CHOCOLATE_BOX_CENTER_Z) <= 0.025):
                return number, x, y, True
        return None, x, y, abs(z - house.CHOCOLATE_BOX_CENTER_Z) <= 0.025

    @staticmethod
    def _object_id(record):
        """Stable identity of a box: four boxes share each colour (one per table), so its home table is part of it."""
        return f"{record['colour']} box of table {record['initial_table']}"

    def _seed_object_memory(self, records, nodes):
        """Record every box not yet remembered at its measured position: that first sighting is its original position.
        A box first seen OFF every table (in the hand, on the floor) gets the house map's position on its own table as its
        original position (fix log #102: a new process found the blue box of table 3 in the hand and could not return it,
        because nothing was remembered for it); its current place is recorded as measured, status unverified."""
        mem, sim = self._object_memory(), self.nao.name
        for record in records:
            obj = self._object_id(record)
            if mem.object_get(obj, sim=sim) is None:
                table, x, y, _ = self._box_location(record["node"], nodes)
                if table is not None:
                    mem.object_record(obj, "on_table", sim=sim, table=table, x=x, y=y)
                elif record.get("item") is not None and record.get("initial_table") is not None:
                    c = record["center"]
                    mem.object_record(obj, "unverified", sim=sim, table=None, x=c[0], y=c[1],
                                      picked_from=(record["initial_table"], record["item"]["x"], record["item"]["y"]))

    def _t_object_locations(self):
        """Remembered and measured location of every chocolate box, and the free/occupied box slots of every table."""
        try:
            return self._object_locations()
        except ValueError as exc:                    # e.g. a tipped-over box: report it instead of crashing the tool
            return {"status": "failed", "message": f"cannot read the chocolate boxes: {exc}"}

    def _object_locations(self):
        if self.sim != "webots":
            return {"status": "rejected", "message": "object locations are tracked in Webots only"}
        from .table_manipulation import free_table_spots, slot_index, table_slots
        nodes = self.nao._named_root_nodes()
        records = self.nao.chocolate_box_records(nodes, allow_tipped=True)
        self._seed_object_memory(records, nodes)
        mem, sim = self._object_memory(), self.nao.name
        boxes, tables = [], {n: {"occupied": [], "free_slots": []} for n in range(1, len(house.TABLES) + 1)}
        for record in records:
            obj = self._object_id(record)
            table, x, y, upright = self._box_location(record["node"], nodes)
            row = mem.object_get(obj, sim=sim) or {}
            held = self._carry_state is not None and self._carry_state["record"]["name"] == record["name"]
            consistent = (row.get("status") == "held") == held and (
                held or (row.get("cur_table") == table and row.get("cur_x") is not None
                         and math.hypot(row["cur_x"] - x, row["cur_y"] - y) <= 0.02))
            boxes.append({"object": obj, "measured": {"table": table, "xy": [round(x, 3), round(y, 3)], "upright": upright, "held": held},
                          "remembered": {k: (round(v, 3) if isinstance(v, float) else v) for k, v in row.items() if k not in ("sim", "t")},
                          "memory_matches_simulation": consistent})
            if table is not None:
                r = record["node"].getOrientation()
                tables[table]["occupied"].append({"object": obj, "xy": [round(x, 3), round(y, 3)],
                                                  "yaw_deg": round(math.degrees(math.atan2(r[3], r[0])), 1)})
        for number in tables:
            item, _ = self.nao.table_node(number, nodes)
            size = house.box_world_size(item)
            occupied = [{"x": o["xy"][0], "y": o["xy"][1], "sx": size[0], "sy": size[1]} for o in tables[number]["occupied"]]
            tables[number]["free_slots"] = [[round(a, 3), round(b, 3)] for a, b in free_table_spots(item, occupied)]
            # Per-slot inventory of the fixed eight-slot row, from the same measurement
            occupied_named = [{**o, "object": src["object"], "yaw_deg": src["yaw_deg"]}
                              for o, src in zip(occupied, tables[number]["occupied"])]
            slots, off_slot = table_slots(item, occupied_named)
            tables[number]["slots"] = slots
            tables[number]["off_slot"] = [o["object"] for o in off_slot]
            tables[number]["full"] = not tables[number]["free_slots"]
            for o in tables[number]["occupied"]:
                o["slot"] = slot_index(item, o["xy"])
        off = self._off_table_boxes(records)
        msg = "chocolate box locations (measured now, compared with memory)"
        if off:
            msg += "; NOT on a table: " + "; ".join(f"{o['object']} {o['where']} at ({o['xyz'][0]}, {o['xyz'][1]})" for o in off)
        return {"status": "ok", "message": msg, "data": {"boxes": boxes, "tables": tables, "off_table": off}}

    # A box lying on the floor is out of the NAO's reach: the sideways pinch (the only grip measured live to hold a box)
    # puts a held box's centre at least 0.152 m below the robot origin (arm hanging straight down beside the thigh,
    # reach_kinematics), i.e. about 0.15 m above the floor when standing (origin 0.306 m); a box on the floor has its
    # centre at 0.0125 m (fix log #102). Updated from the live measurement in drop_diagnosis_live.py.
    LOWEST_PINCH_BOX_Z_M = 0.154

    def _off_table_boxes(self, records=None):
        """Every chocolate box that is not standing upright on a table, measured now (fix log #102): on the floor, in the
        robot's hand, in the air, or tipped over (on a table or elsewhere). [] when all boxes stand on tables."""
        if records is None:
            records = self.nao.chocolate_box_records(self.nao._named_root_nodes(), allow_tipped=True)
        held_name = self._carry_state["record"]["name"] if self._carry_state is not None else None
        out = []
        for r in records:
            c = self.nao._box_center(r["node"])
            support = house.box_support(*c)
            upright = not r.get("tipped")
            on_table = isinstance(support, str) and support.startswith("table ")
            if on_table and upright: continue
            if r["name"] == held_name: where = "held in the robot's hand"
            elif support == "floor": where = "on the floor" + ("" if upright else ", lying on its side")
            elif on_table: where = f"tipped over on {support}"
            elif support is None: where = "in the air (in or against the robot's hand)"
            else: where = f"on the {support}" + ("" if upright else ", tipped")
            out.append({"object": self._object_id(r), "name": r["name"], "colour": r["colour"], "home_table": r["initial_table"],
                        "where": where, "support": support, "upright": upright, "xyz": [round(v, 3) for v in c],
                        "room": house.room_of(c[0], c[1])})
        return out

    def _table_camera_census(self, number, colours):
        """Walk to the viewing stand in front of table `number`, correct the position (`_back_to_table_stand`), point the
        head at the slot row and take a real camera picture; count the boxes of each colour the camera sees ON the
        table's slots: a colour blob counts only if its centre is where a slot of this table appears in the image.
        Slots whose projection is not inside the picture (with a margin of a box) get another picture with the head
        turned toward them (one per side), and are judged from that one (live 8 Dec: end slots 0 and 7 repeatedly fell at or just past the
        frame edge, so a placed box was "not confirmed"). Each slot is judged from exactly one picture."""
        walk = self._walk_to_table_front(number)
        if walk["status"] != "ok":
            return {**walk, "message": f"could not reach table {number} to look at it: {walk['message']}"}
        back = self._back_to_table_stand(number)
        from .camera_detection import CameraDetector
        from .vision_nav import project_point
        if not hasattr(self, "_camera_detector"): self._camera_detector = CameraDetector()
        item = next(it for it in house.ITEMS if it["label"] == f"table {number}")
        slot_xy = [house.table_slot_xy(item, offset) for offset in house.TABLE_BOX_SLOTS]

        def picture(head_deg):
            turned = 0.0
            if head_deg and self.sim == "webots" and hasattr(self.nao, "move_joints"):
                if self._turn_head(head_deg, 0.0, lambda: self.stopped): turned = head_deg
                else: self._turn_head(0.0, head_deg, lambda: False)
            try:
                view = self.nao.camera_view() if hasattr(self.nao, "camera_view") else None
            finally:
                if turned: self._turn_head(0.0, turned, lambda: False)
            if view is None: return None
            png, width, height, fov, cam_pos, cam_R = view
            margin = max(12.0, width / 50.0)
            inside = {}
            for k, (x, y) in enumerate(slot_xy):
                uv = project_point(cam_pos, cam_R, (x, y, house.CHOCOLATE_BOX_CENTER_Z), width, height, fov)
                if uv is not None and margin <= uv[0] <= width - margin and 0 <= uv[1] <= height: inside[k] = uv
            found = self._camera_detector.detect_box_colours(png, list(colours))["detections"]
            return {"png": png, "width": width, "inside": inside, "blobs": found, "head_yaw_deg": round(turned, 1)}

        aim = self._row_aim_deg(number)
        first = picture(aim)
        if first is None:
            return {"status": "failed", "message": "no camera picture available"}
        pictures = [first]
        missing = [k for k in range(len(slot_xy)) if k not in first["inside"]]
        if missing:                                   # look toward the slots the first picture did not hold: one more
            p = self._pose()                          # picture per side (both ends can be missing at once)
            def bearing(k):
                return _wrap(math.degrees(math.atan2(slot_xy[k][1] - p["y"], slot_xy[k][0] - p["x"])) - p["yaw_deg"])
            for side in ([k for k in missing if bearing(k) > aim], [k for k in missing if bearing(k) <= aim]):
                if not side: continue
                b = sum(bearing(k) for k in side) / len(side)
                extra = picture(max(-self.ROW_LOOK_MAX_DEG, min(self.ROW_LOOK_MAX_DEG, b)))
                if extra is not None: pictures.append(extra)
        judged = {}                                   # slot -> index of the picture it is judged from
        for i, pic in enumerate(pictures):
            for k in pic["inside"]:
                judged.setdefault(k, i)
        counts, seen = {c: 0 for c in colours}, []
        for i, pic in enumerate(pictures):
            tolerance = max(10.0, pic["width"] / 40.0)
            mine = [(k, uv) for k, uv in pic["inside"].items() if judged.get(k) == i]
            for d in pic["blobs"]:
                x0, y0, x1, y1 = d["bbox_xyxy"]; cu, cv = (x0 + x1) / 2, (y0 + y1) / 2
                near = min(mine, key=lambda s: math.hypot(s[1][0] - cu, s[1][1] - cv), default=None)
                if near is not None and math.hypot(near[1][0] - cu, near[1][1] - cv) <= tolerance:
                    counts[d["colour"]] = counts.get(d["colour"], 0) + 1
                    seen.append({"colour": d["colour"], "slot": near[0], "pixel": [round(cu), round(cv)], "picture": i})
        images = []
        for i, pic in enumerate(pictures):
            path = os.path.join(ROOT, "results_mcp", f"table_{number}_census" + (f"_{i + 1}" if i else "") + ".png")
            os.makedirs(os.path.dirname(path), exist_ok=True)          # results_mcp/ is not in a fresh clone
            with open(path, "wb") as f: f.write(pic["png"])
            images.append(path)
        back["head_yaw_deg"] = [pic["head_yaw_deg"] for pic in pictures]
        return {"status": "ok", "data": {"counts": counts, "seen": seen, "slots_in_view": len(judged),
                                         "slots_not_in_view": [k for k in range(len(slot_xy)) if k not in judged],
                                         "image": images[0], "images": images, "blobs": first["blobs"],
                                         "pictures": [{"image": images[i], "blobs": pic["blobs"],
                                                       "head_yaw_deg": pic["head_yaw_deg"],
                                                       "slots": sorted(k for k, j in judged.items() if j == i)}
                                                      for i, pic in enumerate(pictures)],
                                         "stand": back}}

    ROW_AIM_MIN_DEG, ROW_AIM_MAX_DEG = 1.5, 25.0

    def _row_bearing(self, number):
        """Bearing (deg, left positive) from the robot's heading to the centre of table `number`'s slot row."""
        item = next(it for it in house.ITEMS if it["label"] == f"table {number}")
        pts = [house.table_slot_xy(item, o) for o in house.TABLE_BOX_SLOTS]
        cx, cy = sum(p[0] for p in pts) / len(pts), sum(p[1] for p in pts) / len(pts)
        p = self._pose()
        return _wrap(math.degrees(math.atan2(cy - p["y"], cx - p["x"])) - p["yaw_deg"])

    ROW_LOOK_MAX_DEG = 45.0

    def _row_aim_deg(self, number):
        """Head yaw (deg) that points the camera at the centre of table `number`'s slot row: the row fills the 61 deg
        view with almost no margin, so a few degrees of body heading (turns stop within 11 deg) or the row's offset from
        the table centre (the badge) push an end slot out of the picture (live 8 Dec, survey_check: purple in slot 6 of
        table 3 just outside the right edge). The head turns precisely; 0 below ROW_AIM_MIN_DEG or without head joints."""
        if self.sim != "webots" or not hasattr(self.nao, "move_joints"):
            return 0.0
        bearing = self._row_bearing(number)
        if abs(bearing) < self.ROW_AIM_MIN_DEG:
            return 0.0
        return max(-self.ROW_AIM_MAX_DEG, min(self.ROW_AIM_MAX_DEG, bearing))

    STAND_TOO_CLOSE_M = -0.07           # step back while less than 0.07 m behind the stand (one step lands 0.05-0.15 m)
    STAND_LATERAL_M = 0.08              # off the stand sideways by more than this: side-step first

    def _stand_offset(self, number):
        """(depth, lateral) of the robot relative to table `number`'s viewing stand, in the stand's frame: depth > 0 is
        PAST the stand toward the table, lateral > 0 is to the left when facing the table (m)."""
        (sx, sy), yaw = self._table_front(number)
        p = self._pose()
        c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
        dx, dy = p["x"] - sx, p["y"] - sy
        return dx * c + dy * s, -dx * s + dy * c

    def _stand_depth(self, number):
        return self._stand_offset(number)[0]

    def _back_to_table_stand(self, number, max_steps=4):
        """The census picture needs the viewing stand (0.55 m from the edge, centred on the row: the whole row in view),
        but a walk "arrives" within 0.3 m. Live 8 Dec (box_routes, fix log #93): a robot that had just placed a box stood
        0.17-0.22 m past the stand and the row ran off the bottom and side of the frame (slots missed on tables 2 and 4);
        in the initial survey the robot stood to one side of table 1 and slot 0 (red) was outside the picture. Side-step
        until within STAND_LATERAL_M of the row's centre line, step back until no more than STAND_TOO_CLOSE_M past the
        stand (too far is harmless), then face the table again."""
        depth0, lateral0 = self._stand_offset(number)
        side = back = 0
        for _ in range(max_steps):
            depth, lateral = self._stand_offset(number)
            if abs(lateral) <= self.STAND_LATERAL_M or self.stopped: break
            motion = "side_right" if lateral > 0 else "side_left"
            if self._motion(motion)["status"] != "ok" and self._motion(motion + "_short")["status"] != "ok": break
            side += 1
        for _ in range(max_steps):
            depth, lateral = self._stand_offset(number)
            if depth <= self.STAND_TOO_CLOSE_M or self.stopped: break
            if self._motion("backward")["status"] != "ok" and self._motion("backward_short")["status"] != "ok": break
            back += 1
        if side or back:
            self._face_heading(self._table_front(number)[1], f"table {number}")
        depth, lateral = self._stand_offset(number)
        return {"past_stand_before_m": round(depth0, 3), "past_stand_after_m": round(depth, 3),
                "lateral_before_m": round(lateral0, 3), "lateral_after_m": round(lateral, 3),
                "steps_back": back, "side_steps": side}

    def _t_survey_boxes(self, table=None):
        """Identify the boxes on the tables by camera: walk to each table's viewing stand (one table, or all four nearest
        first), take one top-camera picture and report the colour seen in each of the table's slots (colour segmentation;
        a blob counts only where a slot appears in the image). Nothing is read from the simulator's box positions."""
        p = self._pose()
        numbers = [table] if table is not None else [n for n, *_ in sorted(
            house.TABLES, key=lambda t: math.hypot(t[2] - p["x"], t[3] - p["y"]))]
        tables, failed = [], []
        for number in numbers:
            if self.stopped:
                failed.append({"table": number, "message": "stopped"}); break
            census = self._table_camera_census(number, list(house.CHOCOLATE_COLOURS))
            if census["status"] != "ok":
                failed.append({"table": number, "message": census.get("message")}); continue
            d = census["data"]
            by_slot = {}
            for s in d["seen"]: by_slot.setdefault(s["slot"], []).append(s["colour"])
            slots = [{"slot": k, "colour": cs[0] if len(cs) == 1 else None, **({"conflict": cs} if len(cs) > 1 else {})}
                     for k, cs in sorted(by_slot.items())]
            tables.append({"table": number, "room": next(r for n, r, *_ in house.TABLES if n == number),
                           "boxes": slots, "counts": {c: n for c, n in d["counts"].items() if n},
                           "slots_in_view": d["slots_in_view"], "slots_not_in_view": d.get("slots_not_in_view", []),
                           "image": os.path.relpath(d["image"], ROOT).replace("\\", "/")})
            if self.sim == "webots":
                from orbit_ros import auto_evidence
                for i, pic in enumerate(d.get("pictures") or [{"image": d["image"], "blobs": d.get("blobs", [])}]):
                    auto_evidence.annotate_detection(open(pic["image"], "rb").read(), {
                        "method": "colour segmentation", "detections": pic.get("blobs", []),
                        "context": {"tool": "survey_boxes", "table": number, "boxes": slots, "picture": i + 1,
                                    "head_yaw_deg": pic.get("head_yaw_deg"), "slots_judged": pic.get("slots")}},
                        tag=f"survey_table_{number}" + (f"_view{i + 1}" if i else ""))
        seen = sum(len(t["boxes"]) for t in tables)
        status = "ok" if tables and not failed else ("failed" if not tables else "partial")
        return {"status": status, "message": f"camera survey of {len(tables)} table(s): {seen} box(es) identified"
                + (f"; not surveyed: {', '.join(str(f['table']) for f in failed)}" if failed else ""),
                "data": {"tables": tables, "not_surveyed": failed, "perception": "image"}}

    def _t_recover_missing_boxes(self, table, experimental):
        """Find boxes missing from `table` and bring each back from wherever it really is (see _recover_missing_boxes)."""
        try:
            return self._recover_missing_boxes(table, experimental)
        except ValueError as exc:
            return {"status": "failed", "message": f"cannot read the chocolate boxes: {exc}"}

    def _recover_missing_boxes(self, table, experimental):
        """A box is missing from `table` only when two independent observations agree: the measured position of that exact
        box (its identity includes its original table, so a same-coloured box from another table cannot hide it) is not on
        `table`, AND the robot's own camera, looking at `table`, sees exactly as many boxes of that colour on its slots as
        are measured there. Persistent memory supplies the remembered location; a disagreement means the box was moved
        without the robot (reported, and corrected after the verified placement). Each confirmed box is fetched from the
        table it really stands on and put on its original position, or on the nearest free slot of `table` when that is
        occupied; nothing else is moved. Memory changes only after the placement is measured on `table`."""
        if self.sim != "webots":
            return {"status": "rejected", "message": "recovering boxes requires Webots physics and the camera"}
        if self._carry_state is not None:
            return {"status": "rejected", "message": "a chocolate box is being held; place it first"}
        from .table_manipulation import free_table_spots
        nodes = self.nao._named_root_nodes()
        records = self.nao.chocolate_box_records(nodes, allow_tipped=True)     # a box lying on its side is reported, not fatal
        self._seed_object_memory(records, nodes)
        mem, sim = self._object_memory(), self.nao.name
        measured = {r["name"]: self._box_location(r["node"], nodes) for r in records}
        missing = []
        for record in records:
            row = mem.object_get(self._object_id(record), sim=sim)
            if row is None or row["home_table"] != table: continue
            where = measured[record["name"]]
            if where[0] != table:
                missing.append((record, row, where))
        if not missing:
            return {"status": "ok", "message": f"no box is missing from table {table}", "data": {"missing": []}}
        census = self._table_camera_census(table, sorted({r["colour"] for r, _, _ in missing}))
        if census["status"] != "ok":
            return {**census, "message": f"cannot confirm the missing boxes visually: {census['message']}"}
        counts = census["data"]["counts"]
        confirmed, unconfirmed = [], []
        for record, row, (cur, x, y, upright) in missing:
            obj = self._object_id(record)
            expected = sum(1 for r in records if r["colour"] == record["colour"] and measured[r["name"]][0] == table)
            entry = {"object": obj, "measured_table": cur, "remembered_table": row["cur_table"],
                     "camera_count_on_table": counts.get(record["colour"], 0), "measured_count_on_table": expected}
            if row["cur_table"] != cur:
                entry["note"] = (f"memory has it on table {row['cur_table']} but it is measured on "
                                 f"{'table ' + str(cur) if cur else 'no table'}: it was moved without the robot")
            why = []
            if counts.get(record["colour"], 0) != expected:
                why.append(f"the camera sees {counts.get(record['colour'], 0)} {record['colour']} box(es) on table {table}, "
                           f"the measurement {expected}")
            if cur is None and house.box_support(*self.nao._box_center(record["node"])) == "floor":
                why.append(f"it lies on the floor at ({x:.2f}, {y:.2f}); the NAO's right hand cannot reach the floor (the "
                           f"lowest box centre its pinch reaches is {self.LOWEST_PINCH_BOX_Z_M:.2f} m, a box on the floor is at "
                           "0.0125 m); a person has to put it back")
            elif cur is None: why.append("it is not standing on any table")
            elif not upright: why.append("it is tipped over")
            if why: unconfirmed.append({**entry, "not_recovered_because": why})
            else: confirmed.append((record, row, cur, entry))
        recovered = []
        for record, row, cur, entry in confirmed:
            if self.stopped:
                return {"status": "cancelled", "message": "recovery cancelled", "data": {"recovered": recovered}}
            item = next(it for it in house.ITEMS if it["label"] == f"table {table}")
            size = house.box_world_size(item)
            others = []
            for r in self.nao.chocolate_box_records(self.nao._named_root_nodes(), allow_tipped=True):
                if r["name"] == record["name"]: continue
                t, bx, by, _ = self._box_location(r["node"])
                if t == table: others.append({"x": bx, "y": by, "sx": size[0], "sy": size[1]})
            home = (row["home_x"], row["home_y"])
            # its home slot counts as free only with the same finger clearance every placement needs (it used to accept
            # any spot the box did not overlap, so a box could be set down 4 mm from an off-slot neighbour)
            home_free = any(math.dist(home, p) <= 1e-3 for p in free_table_spots(item, others))
            if home_free: spot, where_to = home, "its original position"
            else:
                free = sorted(free_table_spots(item, others), key=lambda p: math.hypot(p[0] - home[0], p[1] - home[1]))
                if not free:
                    unconfirmed.append({**entry, "not_recovered_because": [f"table {table} has no free slot"]}); continue
                spot, where_to = free[0], "the nearest free slot (its original position is occupied)"
            result = self._t_transfer_chocolate_box(record["colour"], cur, table, experimental, spot=spot, box_name=record["name"])
            after_table, ax, ay, _ = self._box_location(record["node"])
            after_row = mem.object_get(entry["object"], sim=sim) or {}
            verified = (result["status"] == "ok" and after_table == table and after_row.get("cur_table") == table
                        and after_row.get("status") == "on_table")
            recovered.append({**entry, "placed_on": where_to, "status": "ok" if verified else "failed",
                              "message": result["message"], "placement_error_m": (result.get("data") or {}).get("placement_error_m"),
                              "measured_after": [after_table, round(ax, 3), round(ay, 3)]})
            if not verified: break                       # do not continue on an unverified state
        complete = (len(recovered) == len(confirmed) and all(r["status"] == "ok" for r in recovered) and not unconfirmed)
        return {"status": "ok" if complete else "failed",
                "message": recovery_summary(table, len(missing), recovered, unconfirmed),
                "data": {"recovered": recovered, "not_recovered": unconfirmed, "camera": census["data"]}}

    def _t_return_chocolate_box(self, colour, experimental, home_table=None):
        """Carry a box back to the exact position it was first seen at (from memory), only if that position is free."""
        try:
            return self._return_chocolate_box(colour, experimental, home_table)
        except ValueError as exc:
            return {"status": "failed" if self._carry_state else "rejected", "message": str(exc)}

    def _return_chocolate_box(self, colour, experimental, home_table=None):
        if self.sim != "webots":
            return {"status": "rejected", "message": "returning a chocolate box requires Webots physics"}
        nodes = self.nao._named_root_nodes()
        records = self.nao.chocolate_box_records(nodes, allow_tipped=True)     # a tipped box elsewhere must not block this
        self._seed_object_memory(records, nodes)
        mem, sim = self._object_memory(), self.nao.name
        candidates = []
        for record in records:
            if record["colour"] != colour or (home_table is not None and record["initial_table"] != home_table): continue
            row = mem.object_get(self._object_id(record), sim=sim)
            if row is None or row["home_table"] is None: continue
            held = self._carry_state is not None and self._carry_state["record"]["name"] == record["name"]
            table, x, y, _ = (None, None, None, None) if held else self._box_location(record["node"], nodes)
            away = held or table != row["home_table"] or math.hypot(x - row["home_x"], y - row["home_y"]) > 0.01
            candidates.append((record, row, held, table, away))
        if home_table is not None and not candidates:
            return {"status": "rejected", "message": f"no remembered {colour} box from table {home_table}"}
        moved = [c for c in candidates if c[4]]
        if not moved:
            which = f"the {colour} box of table {home_table}" if home_table is not None else f"every {colour} box"
            return {"status": "ok", "message": f"{which} is already at its original position"}
        if len(moved) > 1:
            return {"status": "rejected", "message": f"{len(moved)} {colour} boxes are away from their original positions "
                    f"(home tables {sorted(c[1]['home_table'] for c in moved)}); say which with home_table"}
        record, row, held, table, _ = moved[0]
        obj = self._object_id(record)
        if self._carry_state is not None and not held:
            return {"status": "rejected", "message": "another chocolate box is being held; place it first"}
        if held:
            table = self._carry_state["from_table"]
        elif table is None:
            return {"status": "rejected", "message": f"the {obj} is not standing on a table; it cannot be picked up safely"}
        home = (row["home_x"], row["home_y"])
        result = self._t_transfer_chocolate_box(colour, table, row["home_table"], experimental, spot=home, box_name=record["name"])
        if result["status"] == "ok":
            result["message"] = f"returned the {obj} to its original position on table {row['home_table']}"
        return result

    def _transfer_chocolate_box(self, colour, from_table, to_table, spot_override=None, box_name=None):
        same_table = from_table == to_table and spot_override is None   # moved to another free slot of its own table
        carry_data = {"carrying": True, "colour": colour, "from_table": from_table, "to_table": to_table}
        try:
            from .table_manipulation import find_approach, free_table_spots

            nodes = self.nao._named_root_nodes()
            source_item, _ = self.nao.table_node(from_table, nodes)
            destination_item, destination_node = self.nao.table_node(to_table, nodes)
            records = self.nao.chocolate_box_records(nodes, allow_tipped=True)   # tipped boxes: obstacles, never picked
            self._seed_object_memory(records, nodes)
            mem, mem_sim = self._object_memory(), self.nao.name
            protected_nodes = [
                (item["label"], nodes[f"{item['label'].replace(' ', '_')}_{i}"])
                for i, item in enumerate(house.ITEMS)
                if (item["obstacle"] or item["mass"] is not None)
                and f"{item['label'].replace(' ', '_')}_{i}" in nodes
            ]

            def on_table(center, table_item, size):
                return (abs(center[0] - table_item["x"]) + size[0] / 2 <= table_item["sx"] / 2 + 0.005
                        and abs(center[1] - table_item["y"]) + size[1] / 2 <= table_item["sy"] / 2 + 0.005)

            carrying = self._carry_state is not None
            if not carrying:
                self._forget_transient()                 # a new pickup: plan from the map and what the sensors see now
            if carrying:
                record = self._carry_state["record"]
                rest_arm = self._carry_state.get("rest_arm")
                if self._carry_state["colour"] != colour or self._carry_state["from_table"] != from_table:
                    return {"status": "rejected",
                            "message": "another chocolate box is being held; retry its transfer with the same colour and source table"}
                if self._carry_monitor is None:
                    return {"status": "failed", "message": "the held box has no active safety monitor; do not move the robot"}
            else:
                candidates = [
                    record for record in records
                    if record["colour"] == colour and (box_name is None or record["name"] == box_name)
                    and not record.get("tipped")
                    and on_table(record["center"], source_item, house.box_world_size(source_item))
                    and abs(record["center"][2] - house.CHOCOLATE_BOX_CENTER_Z) <= 0.025
                ]
                if len(candidates) != 1:
                    return {"status": "rejected", "message": (
                        f"expected one {colour} box on table {from_table}, found {len(candidates)}; "
                        "the source must be unambiguous and the box must be upright"
                        # tell the planner which tool can help (fix log #142): asking again cannot succeed
                        + ("" if candidates else f". If the box was moved to another table, recover_missing_boxes(table={from_table}, "
                                                 "experimental=true) finds it and brings it back first"))}
                record = candidates[0]
                rest_arm = self.nao.arm_angles()

            def approach_to(target, table_item, yaw_offset=0.0):
                positions = self.nao.joint_positions()
                from .reach_kinematics import ARM_JOINTS
                limits = [(positions[name]["min_rad"], positions[name]["max_rad"]) for name in ARM_JOINTS]
                pose = self._pose()
                return find_approach(target, table_item, self._boxes(), (pose["x"], pose["y"]),
                                     positions, limits, self.CLEAR_TIGHT,
                                     robot_z=self.nao.node.getPosition()[2], yaw_offset_deg=yaw_offset)

            dest_size = house.box_world_size(destination_item)

            def destination_occupied(moving):
                """Boxes measured on the destination table now (Supervisor), except the one being moved; on its own table
                the slot it was picked from counts as taken (it must go to ANOTHER slot)."""
                taken = []
                if same_table:
                    taken.append({"x": moving["center"][0], "y": moving["center"][1], "sx": dest_size[0], "sy": dest_size[1]})
                for other in records:
                    if other["node"].getId() == moving["node"].getId():
                        continue
                    center = self.nao._box_center(other["node"])
                    if on_table(center, destination_item, dest_size):
                        taken.append({"x": center[0], "y": center[1], "sx": dest_size[0], "sy": dest_size[1]})
                return taken

            if not carrying:
                from .table_manipulation import slot_index as _slot_index, yaw_off_table_deg, SLOT_YAW_TOLERANCE_DEG
                # Already where it was asked to go (in the slot AND straight, as a placement must be): nothing is moved.
                _r = record["node"].getOrientation()
                if (spot_override is not None and from_table == to_table
                        and yaw_off_table_deg(math.degrees(math.atan2(_r[3], _r[0])), destination_item) <= SLOT_YAW_TOLERANCE_DEG
                        and _slot_index(destination_item, record["center"]) is not None
                        and _slot_index(destination_item, record["center"]) == _slot_index(destination_item, spot_override)):
                    return {"status": "ok", "message": f"the {colour} box already stands in that slot of table {to_table}; not moved",
                            "data": {"colour": colour, "from_table": from_table, "to_table": to_table, "moved": False,
                                     "slot": _slot_index(destination_item, record["center"]),
                                     "placed_at": [round(record["center"][0], 3), round(record["center"][1], 3)]}}
                # A full destination is found BEFORE anything is picked up (it used to be found only with the box in
                # the hand, which then had to be carried back).
                if spot_override is None and not free_table_spots(destination_item, destination_occupied(record)):
                    return {"status": "rejected",
                            "message": f"table {to_table} has no free slot (all eight slots are taken or blocked); "
                                       "nothing was picked up",
                            "data": {"colour": colour, "from_table": from_table, "to_table": to_table, "reason": "destination_full"}}
                # A box standing close on the robot's RIGHT of the one to pick is under the right wrist while the hand
                # comes down (live 8 Dec, box_routes5b: a missed grasp left blue 4.5 cm from red in slot 0 of table 2;
                # all four red pickups then touched blue with RWristYaw in the approach phase). Refused before moving.
                from .table_manipulation import pickup_wrist_neighbours, pickup_forearm_neighbours
                src_size = house.box_world_size(source_item)
                src_others = []
                for other in records:
                    if other["node"].getId() == record["node"].getId():
                        continue
                    c = self.nao._box_center(other["node"])
                    if on_table(c, source_item, src_size):
                        src_others.append({"x": c[0], "y": c[1], "object": self._object_id(other)})
                blockers = pickup_wrist_neighbours(record["center"], src_others, self._table_front(from_table)[1])
                if blockers:
                    b = blockers[0]
                    return {"status": "rejected",
                            "message": (f"the {b['object']} stands {b['distance_m'] * 100:.1f} cm from the {colour} box on the "
                                        f"robot's right, where the right wrist comes down; move that box into a free slot "
                                        f"first; nothing was moved"),
                            "data": {"colour": colour, "from_table": from_table, "to_table": to_table,
                                     "reason": "wrist_side_neighbour", "blocking": blockers}}
                from .table_manipulation import pickup_yaw_offset
                square_yaw = self._table_front(from_table)[1]
                for attempt in range(self.GRASP_ATTEMPTS):
                    # Pickup stance yaw (fix log #117): stand turned so that the box meets the fingers at the angle at
                    # which every measured grasp held; measured again before each attempt (a miss can turn the box).
                    _r = record["node"].getOrientation()
                    source_box_yaw = math.degrees(math.atan2(_r[3], _r[0]))
                    pick_offset = pickup_yaw_offset(source_item, source_box_yaw)
                    pick_note = None
                    if pick_offset and pickup_wrist_neighbours(record["center"], src_others, square_yaw + pick_offset):
                        pick_offset, pick_note = 0.0, "wrist_side_neighbour_when_turned"
                    if pick_offset and pickup_forearm_neighbours(record["center"], src_others, square_yaw + pick_offset):
                        pick_offset, pick_note = 0.0, "forearm_side_neighbour_when_turned"   # fix log #122
                    source_approach = approach_to(record["center"], source_item, pick_offset) if pick_offset else None
                    if pick_offset and source_approach is None:
                        pick_offset, pick_note = 0.0, "no_reachable_turned_stance"
                    if source_approach is None:
                        source_approach = approach_to(record["center"], source_item)
                    self._log({"event": "pickup_stance_yaw", "colour": colour, "table": from_table, "attempt": attempt + 1,
                               "box_yaw_deg": round(source_box_yaw, 1), "stance_offset_deg": round(pick_offset, 1),
                               "fallback": pick_note})
                    if source_approach is None:
                        return {"status": "rejected",
                                "message": f"no safe, reachable front approach to the {colour} box on table {from_table}"}
                    reached = self._front_approach(source_approach, f"table {from_table}",
                                                   inspect=(colour, from_table, record["center"]),
                                                   raise_hand=True)
                    if reached["status"] != "ok":
                        self._release_raised_arm(rest_arm)
                        # Settling ran out of steps (live sweep 2026-12-05: the box stayed 2-5 mm outside the pinch band
                        # while short side steps of 37-44 mm alternated left/right; the band is narrower than one short
                        # step plus its landing noise). Nothing was touched: one fresh approach re-rolls the landing.
                        if ((reached.get("data") or {}).get("settle_exhausted") and not self.stopped
                                and attempt + 1 < self.GRASP_ATTEMPTS):
                            self._log({"event": "approach_retry", "colour": colour, "table": from_table,
                                       "reason": reached["message"]})
                            continue
                        return reached
                    self._stage("at_source_table", table=from_table, colour=colour, focus=record["center"][:2])
                    grasped = self.nao.grasp_chocolate_box(record, source_approach.target,
                                                           protected_nodes, lambda: self.stopped,
                                                           arm_seed=source_approach.arm_solution)
                    self._stage("grasp_" + ("lifted" if grasped["status"] == "ok" else "failed"), table=from_table,
                                colour=colour, focus=record["center"][:2], message=grasped.get("message"))
                    # every grasp attempt with its measured geometry, for live diagnosis of misses (fix log #104)
                    self.grasp_attempts.append({"colour": colour, "table": from_table, "attempt": attempt + 1,
                                                "status": grasped["status"], "message": grasped.get("message"),
                                                "pickup_stance_offset_deg": round(pick_offset, 1),
                                                "pickup_stance_fallback": pick_note,
                                                **{k: v for k, v in (grasped.get("data") or {}).items()
                                                   if k.endswith("_robot_frame_m") or k in ("lift_m", "arm_rad")},
                                                "finger_contacts": len((grasped.get("data") or {}).get("finger_contacts") or []),
                                                "diagnostics": copy.deepcopy(getattr(self.nao, "last_grasp_diag", None))})
                    self._log({"event": "grasp_attempt", **self.grasp_attempts[-1]})
                    carry_monitor = grasped.pop("_carry_monitor", None)
                    if carry_monitor is not None:
                        self._carry_monitor = carry_monitor
                        self._carry_state = {"record": record, "colour": colour, "from_table": from_table,
                                             "rest_arm": rest_arm}
                    if grasped["status"] == "ok":
                        break
                    if self._carry_state:
                        grasped["data"] = {**grasped.get("data", {}), **carry_data}
                        return grasped
                    self._abandon_grasp(rest_arm)           # nothing held: open the hand, lift it clear, step back, lower it
                    # Retry a miss that left the box upright on its table, nudged at most as far as the close phase allows
                    # (4 cm, under half the 9 cm slot pitch, so it cannot reach a neighbour): live, after six misses the box
                    # stood upright 2-3 cm beside the hand's pinch point; a fresh approach to its measured position is cheap.
                    now = self.nao._box_center(record["node"])
                    undisturbed = (math.hypot(now[0] - record["center"][0], now[1] - record["center"][1]) <= 0.045
                                   and abs(now[2] - house.CHOCOLATE_BOX_CENTER_Z) <= 0.025)
                    if self.stopped or not undisturbed or attempt + 1 >= self.GRASP_ATTEMPTS:
                        if attempt:
                            grasped["message"] = f"{grasped['message']} (after {attempt + 1} attempts)"
                        # where the missed box stands now: a box nudged off its slot breaks the row and can block
                        # the next pickup beside it, so the caller is told (fix log #104)
                        from .table_manipulation import slot_index as _slot_now
                        k_now = _slot_now(source_item, now) if on_table(now, source_item, house.box_world_size(source_item)) else None
                        grasped["data"] = {**(grasped.get("data") or {}), "box_now": [round(v, 4) for v in now],
                                           "box_moved_in_last_attempt_m": round(math.dist(now[:2], record["center"][:2]), 4),
                                           "box_slot_now": k_now, "box_off_slot": k_now is None}
                        if k_now is None and undisturbed:
                            grasped["message"] += "; the box was nudged off its slot and should be moved into a free slot"
                        return grasped
                    record = {**record, "center": now}
                    self._log({"event": "grasp_retry", "colour": colour, "table": from_table, "reason": grasped["message"]})
                # the grip, lift and connector lock are confirmed by grasp_chocolate_box: only now is the box "held"
                mem.object_record(self._object_id(record), "held", sim=mem_sim, picked_from=(from_table, record["center"][0], record["center"][1]),
                                  dest_table=to_table)
                backed = self._back_off(f"table {from_table}")
                if backed["status"] != "ok":
                    return {**backed, "data": {**backed.get("data", {}), **carry_data}}

            occupied = destination_occupied(record)          # measured again now, after the pickup
            # Placement yaw compensation (fix log #111): the box is rigid in the locked hand; stand turned by the opposite
            # of its yaw relative to the robot so that it is released along the table.
            from .table_manipulation import placement_yaw_offset
            _r = record["node"].getOrientation()
            held_box_yaw = math.degrees(math.atan2(_r[3], _r[0]))
            yaw_offset = placement_yaw_offset(destination_item, held_box_yaw, self._pose()["yaw_deg"])
            yaw_compensation = {"held_box_yaw_deg": round(held_box_yaw, 1), "stance_offset_deg": round(yaw_offset, 1),
                                "applied": bool(yaw_offset)}
            destination_options = []
            if spot_override is not None:
                sx, sy = dest_size
                fits = (on_table((*spot_override, 0.0), destination_item, dest_size)
                        and not any(abs(spot_override[0] - o["x"]) < (sx + o["sx"]) / 2 + 0.01
                                    and abs(spot_override[1] - o["y"]) < (sy + o["sy"]) / 2 + 0.01 for o in occupied))
                if not fits:
                    return {"status": "failed" if self._carry_state else "rejected",
                            "message": f"the requested position on table {to_table} is occupied or off the table; "
                                       "no box was displaced", **({"data": carry_data} if self._carry_state else {})}
            # Deterministic slot choice (slot_choice_key): the first free slot of the fixed row without a box under the
            # wrist, lowest index first; only if no such slot is reachable, the next one in the same order. It used to be
            # the slot with the fewest neighbours and the shortest walk, which spread boxes over the row run by run.
            from .table_manipulation import slot_choice_key, slot_index
            occupied_idx = {k for k in (slot_index(destination_item, (o["x"], o["y"])) for o in occupied) if k is not None}
            if spot_override is not None:
                candidates_xy = [tuple(spot_override)]
            else:
                candidates_xy = sorted(free_table_spots(destination_item, occupied),
                                       key=lambda p: slot_choice_key(slot_index(destination_item, p), occupied_idx))
            from .table_manipulation import pickup_forearm_neighbours, turned_approach
            for spot in candidates_xy:
                # The turned placement stance brings a right-hand slot neighbour under the forearm exactly as the turned
                # pickup stance does (fix log #127; live 9 Dec mcp_grasp_subset2: return red to slot 0 of table 1 at
                # +31.2 deg, RWristYaw touched blue in slot 1 while placing). Such a slot is placed from the square stance.
                turned_blocked = bool(yaw_offset) and bool(pickup_forearm_neighbours(
                    spot, occupied, self._table_front(to_table)[1] + yaw_offset))
                approach = None
                if yaw_offset and not turned_blocked:
                    # the full turn, or else the largest smaller turn that passes the same checks (fix log #137)
                    approach, used = turned_approach(
                        lambda off: approach_to((*spot, house.CHOCOLATE_BOX_CENTER_Z), destination_item, off), yaw_offset,
                        lambda off: bool(pickup_forearm_neighbours(spot, occupied, self._table_front(to_table)[1] + off)))
                    if approach is not None and used != yaw_offset:
                        yaw_compensation.update(used_offset_deg=round(used, 1), remaining_deg=round(yaw_offset - used, 1),
                                                reason="full turn has no safe stance for this slot; largest safe turn used")
                elif not turned_blocked:
                    approach = approach_to((*spot, house.CHOCOLATE_BOX_CENTER_Z), destination_item)
                if turned_blocked:
                    approach = approach_to((*spot, house.CHOCOLATE_BOX_CENTER_Z), destination_item)
                    if approach is not None:
                        yaw_compensation.update(applied=False, reason="forearm_side_neighbour_when_turned; square stance used")
                elif approach is None and yaw_offset:
                    approach = approach_to((*spot, house.CHOCOLATE_BOX_CENTER_Z), destination_item)
                    if approach is not None:
                        yaw_compensation.update(applied=False,
                                                reason="no safe turned stance for this slot; square stance used")
                if approach is not None:
                    destination_options.append((approach, spot))
                    break                                   # the first reachable slot in the fixed order
            if not destination_options:
                return {"status": "failed",
                        "message": "the box is held safely, but table "
                        f"{to_table} has no clear reachable placement; retry the same transfer with another destination",
                        "data": carry_data}
            destination_approach, spot = destination_options[0]
            dest_slot = slot_index(destination_item, spot)
            self._log({"event": "placement_yaw_compensation", "colour": colour, "to_table": to_table, **yaw_compensation})
            carry_data = {**carry_data, "yaw_compensation": yaw_compensation}
            reached = self._destination_front_approach(destination_approach, f"table {to_table}")
            if reached["status"] != "ok":
                return {**reached, "data": {**reached.get("data", {}), **carry_data}}
            self._stage("at_destination_table", table=to_table, colour=colour, focus=list(spot))
            placed = self.nao.place_chocolate_box(record, spot, destination_approach.target,
                                                  destination_item, destination_node,
                                                  protected_nodes, lambda: self.stopped,
                                                  arm_seed=destination_approach.arm_solution)
            released = placed.pop("_released", False)
            if released:
                table_now, bx, by, _ = self._box_location(record["node"])       # measured, not assumed
                mem.object_record(self._object_id(record), "on_table" if placed["status"] == "ok" and table_now == to_table else "unverified",
                                  sim=mem_sim, table=table_now, x=bx, y=by)
                self._carry_state = None
                self._carry_monitor = None
                done = self._back_off(f"table {to_table}")
                if done["status"] == "ok" and rest_arm is not None:
                    done = self.nao.lower_arm(rest_arm, lambda: self.stopped)
                self.nao.end_carry()
                if placed["status"] == "ok":
                    # Re-measure after stepping back and lowering the arm: a box disturbed after its verified placement
                    # is reported, and memory keeps where it really is (unverified), never the earlier position.
                    verified_at = placed["data"]["box_center"]
                    try:
                        now = self.nao._box_center(record["node"])
                        table_after, ax, ay, upright = self._box_location(record["node"])
                    except ValueError:                    # tipped over: its centre is still the node's position
                        now, table_after, upright = list(record["node"].getPosition()), None, False
                    if now is None or not upright or math.dist(now[:2], verified_at[:2]) > 0.01 or table_after != to_table:
                        if now is not None:
                            mem.object_record(self._object_id(record), "unverified", sim=mem_sim, table=table_after, x=now[0], y=now[1])
                        return {"status": "failed", "message": f"the {colour} box was placed on table {to_table} but was disturbed "
                                f"while the robot stepped back ({'tipped over' if not upright else 'moved'}); memory marks it unverified",
                                "data": {"verified_at": verified_at, "now": [round(v, 4) for v in now] if now else None,
                                         "back_off": done.get("message")}}
                if done["status"] != "ok" and placed["status"] == "ok":
                    # the box is verified on the table: the transfer succeeded; report the robot's position problem
                    placed = {**placed, "warning": f"box placed, but the robot could not step back from table {to_table}: "
                                                   f"{done['message']}"}
            if placed["status"] == "ok":
                placed["data"] = {**placed.get("data", {}), "colour": colour,
                                  "from_table": from_table, "to_table": to_table,
                                  "placed_at": [round(spot[0], 3), round(spot[1], 3)], "slot": dest_slot}
                placed["message"] = (f"moved the {colour} chocolate box to another slot on table {to_table}" if same_table
                                     else f"transferred the {colour} chocolate box from table {from_table} to table {to_table}")
                placed["data"]["picked_at"] = [round(record["center"][0], 4), round(record["center"][1], 4)]
            elif self._carry_state:
                placed["data"] = {**placed.get("data", {}), **carry_data}
            placed["data"] = {**(placed.get("data") or {}), "yaw_compensation": yaw_compensation}
            return placed
        except ValueError as exc:
            return {"status": "failed" if self._carry_state else "rejected",
                    "message": str(exc), **({"data": carry_data} if self._carry_state else {})}

    # front-facing table work ------------------------------------------------------------------------------------------
    TABLE_SETTLE_CLEARANCE = 0.05            # guard limit for the robot origin to the table edge during the last steps
    TABLE_SETTLE_WALL = ROBOT_R              # ... and to the wall the table stands against
    TABLE_SETTLE_REACH = {"forward": (0.11, 0.0), "backward": (-0.11, 0.0), "side_left": (0.0, 0.08), "side_right": (0.0, -0.08),
                          "forward_short": (0.055, 0.0), "backward_short": (-0.055, 0.0), "side_left_short": (0.0, 0.05),
                          "side_right_short": (0.0, -0.05)}

    GRASP_ATTEMPTS = 2                       # a grasp miss that left the box upright, or a settle that ran out of steps,
                                             # is retried once from a fresh approach

    def _front_approach(self, approach, label, inspect=None, raise_hand=False):
        """Walk to the pre-position in front of the table, face the table squarely, optionally confirm the box with the
        camera and raise the hand, then step forward/sideways (guarded) until the target is inside the hand's reach."""
        walk = self._walk_path(approach.preposition, label, arrival_tolerance=0.12)
        if walk["status"] != "ok":
            return walk
        facing = self._face_heading(approach.yaw_deg, label)
        if facing["status"] != "ok":
            return facing
        if inspect is not None:
            colour, table, expect = (tuple(inspect) + (None,))[:3]
            visual = self._t_choose_box_colour(colour, table, expect_xy=expect)
            if visual["status"] != "ok":
                return {"status": "failed",
                        "message": f"camera could not confirm the {colour} box on table {table}: {visual['message']}",
                        "data": {"camera_check": visual.get("data")}}
            if not self.selected_box or self.selected_box.get("table") != table:
                return {"status": "failed", "message": f"camera did not associate the {colour} box with table {table}"}
        if raise_hand:
            raised = self.nao.raise_hand_ready(lambda: self.stopped)
            if raised["status"] != "ok":
                return raised
            self.nao.hold_right_arm()
        return self._settle_front(approach, label)

    def _destination_front_approach(self, approach, label):
        """_front_approach at the destination table, with the box held. A settle that ran out of steps is retried once
        from a fresh approach, as at the source (fix log #49, #144): step back with the box (the same _back_off that
        follows every pickup), walk to the pre-position again, re-face and settle anew. Nothing is released or touched;
        the 16-step settle limit and the reach band are unchanged. Live 14 Dec (plan_repair9, table 1): 6 of the 16 steps
        closed the 0.45 m pre-position gap and a 0.25 m sideways offset; the fine steps then needed two 3-step forward
        corrections (2 x backward_short + forward, net 11 mm); after step 14 the box was 1 mm past the band's landing
        margin, and the second correction ran out of steps (offline replay, FIX_LOG #144)."""
        reached = None
        for attempt in range(self.GRASP_ATTEMPTS):
            reached = self._front_approach(approach, label)
            if (reached["status"] == "ok" or not (reached.get("data") or {}).get("settle_exhausted")
                    or self.stopped or attempt + 1 >= self.GRASP_ATTEMPTS):
                return reached
            backed = self._back_off(label)
            if backed["status"] != "ok":
                return {**backed, "data": {**(backed.get("data") or {}),
                                           "settle_trace": (reached.get("data") or {}).get("settle_trace")}}
            self._log({"event": "approach_retry", "table": label, "holding_box": True, "reason": reached["message"]})
        return reached

    def _face_heading(self, yaw_deg, label, tolerance=11):
        pose = self._pose()
        heading = math.radians(yaw_deg)
        return self._face_point(pose["x"] + 3 * math.cos(heading), pose["y"] + 3 * math.sin(heading), label,
                                tolerance=tolerance)

    SHORT_OF = {"forward": "forward_short", "backward": "backward_short", "side_left": "side_left_short",
                "side_right": "side_right_short"}

    def _settle_front(self, approach, label):
        """Close the last few decimetres facing the table. The pinch reaches only a narrow band of box positions, so the
        next steps are planned from the measured full and short step lengths (table_manipulation.plan_settle); after
        each guarded step the pose is read back and the plan redone."""
        from .table_manipulation import NOMINAL_F, NOMINAL_LY, plan_settle, robot_frame
        try:
            limits = self.nao._arm_limits()
        except ValueError as exc:
            return {"status": "failed", "message": str(exc)}
        clearance = {label: self.TABLE_SETTLE_CLEARANCE, "wall": self.TABLE_SETTLE_WALL}
        from .table_manipulation import REACH_F, SETTLE_STEPS, _robust
        tx, ty, tz = approach.target
        history = []
        # The planned sequence is committed to while each landing matches its prediction: replanning after every step
        # oscillated (live, table 3: a planned [side_left, side_right_short, side_right_short] was replanned after its
        # first step, the fallback stepped right again, and ly alternated -0.138 / -0.067 until the 16-step limit).
        pending, expected = [], None
        for _ in range(16):
            pose = self._pose()
            if abs(_wrap(approach.yaw_deg - pose["yaw_deg"])) > 11:
                # The smallest correction is a 60 + 40 degree pair: at the table edge the raised hand swings into the
                # tabletop (live: "turned 10.8 degrees instead of 60"). Step back from the edge first, then turn; the
                # loop steps in again.
                if history:
                    back = self._motion("backward", clearance_overrides=clearance, reach_overrides=self.TABLE_SETTLE_REACH)
                    if back["status"] not in ("ok", "vetoed"):
                        return {**back, "message": f"could not step back to re-face {label}: {back['message']}",
                                "data": {**(back.get("data") or {}), "settle_trace": history}}
                facing = self._face_heading(approach.yaw_deg, label)
                if facing["status"] != "ok":
                    return facing
                pending, expected = [], None
                continue
            f, ly = robot_frame((tx, ty), (pose["x"], pose["y"]), pose["yaw_deg"])
            history.append((round(f, 3), round(ly, 3)))
            z = tz - self.nao.node.getPosition()[2]
            if pending and expected and math.dist((f, ly), expected) <= 0.025 and not _robust(f, ly, z, limits):
                plan = list(pending)
            else:
                plan = plan_settle(f, ly, z, limits)
            pending, expected = [], None
            if plan == []:
                return {"status": "ok", "data": {"target_robot_frame_m": [round(f, 3), round(ly, 3)],
                                                 "heading_error_deg": round(_wrap(approach.yaw_deg - pose["yaw_deg"]), 1),
                                                 "settle_trace": history}}
            if plan is None:      # far off: close the larger error with a full step
                if f < REACH_F[0] + 0.015:
                    motion = "backward"      # too close for any short step to land in reach: make room first
                elif abs(f - NOMINAL_F) / 0.097 >= abs(ly - NOMINAL_LY) / 0.065:
                    motion = "forward" if f > NOMINAL_F else "backward"
                else:
                    motion = "side_right" if ly < NOMINAL_LY else "side_left"
            else:
                motion = plan[0]
            # A guard veto of the planned step (live: a full step would bring the body within 5 cm of the table edge) is not
            # the end: its short version, then the plan's other steps (their order is free), may still fit. Any other
            # failure (no progress, fall) stops at once.
            candidates = list(dict.fromkeys([motion, self.SHORT_OF.get(motion, motion)] + list((plan or [])[1:])))
            for candidate in candidates:
                result = self._motion(candidate, clearance_overrides=clearance, reach_overrides=self.TABLE_SETTLE_REACH)
                if result["status"] != "vetoed": break
            if result["status"] != "ok":
                return {**result, "message": f"could not settle in front of {label}: {result['message']}",
                        "data": {**(result.get("data") or {}), "settle_trace": history}}
            if plan and candidate == plan[0] and len(plan) > 1:
                df, dl = SETTLE_STEPS[candidate]
                pending, expected = plan[1:], (f - df, ly - dl)
        return {"status": "failed", "message": f"could not settle in front of {label} within 16 steps",
                "data": {"settle_trace": history, "settle_exhausted": True}}

    def _back_off(self, label, steps=2):
        """Step straight back from a table before turning away (the raised hand stays clear of the tabletop).
        A step that makes no progress here is most likely held by contact with the table in front, not by something
        behind: the 'bump' the motion check records behind the robot is dropped again, otherwise that phantom obstacle
        boxes the robot in against the table (live: every later request was refused as unreachable)."""
        for _ in range(steps):
            bumps_before = list(self.bumps)
            result = self._motion("backward")
            if result["status"] != "ok": self.bumps = bumps_before
            if result["status"] == "ok": continue
            # Blocked behind (a chair, a bump) or vetoed: a short step back or a side step still clears the table edge.
            for alternative in ("backward_short", "side_left", "side_right"):
                bumps_before = list(self.bumps)
                if self._motion(alternative)["status"] == "ok": break
                self.bumps = bumps_before
            else:
                return {**result, "message": f"could not step back from {label}: {result['message']}"}
        return {"status": "ok"}

    def _release_raised_arm(self, rest_arm):
        """Best effort after a failed approach: step back if the hand was raised near the table, then lower it."""
        if not self.nao._held_arm_joints:
            return
        self._back_off("the table")
        if rest_arm is not None:
            self.nao.lower_arm(rest_arm, lambda: self.stopped)
        self.nao.end_carry()

    def _abandon_grasp(self, rest_arm):
        """Best effort after a grasp that never lifted the box: open the fingers, lift the hand, step back, lower it."""
        try:
            self.nao.release_held_box()
            fingers = {f"RPhalanx{i}": 1.0 for i in range(1, 9)}
            self.nao.move_joints(fingers, 1.0, lambda: self.stopped, allow_contact_stop=True)
            angles = list(self.nao.arm_angles().values())
            angles[0] -= self.nao.PINCH_LIFT_PITCH
            self.nao.move_arm_to(angles, lambda: self.stopped)
        except ValueError:
            pass
        self._release_raised_arm(rest_arm)

    def _t_get_joint_positions(self):
        if self.sim != "webots":
            return {"status": "rejected", "message": "joint positions require Webots; fake motion does not model joints"}
        try:
            positions = self.nao.joint_positions()
        except ValueError as exc:
            return {"status": "failed", "message": str(exc)}
        return {"status": "ok", "message": "measured joint positions", "data": positions}
    def _t_greet(self): return self._motion("wave")
    def _t_turn_to_object(self, name):
        item = next(it for it in house.ITEMS if it["label"] == name)
        result = self._face_point(item["x"], item["y"], name)
        if result["status"] != "ok": return result
        return {"status": "ok", "message": f"turned to face {name}",
                "data": {"object": name, "pose": self._pose(),
                         "bearing_error_deg": result["data"]["bearing_error_deg"]}}

    def _t_look_at_point(self, x, y):
        if isinstance(x, bool) or isinstance(y, bool) or not isinstance(x, (int, float)) or not isinstance(y, (int, float)):
            return {"status": "rejected", "message": "x and y must be numbers"}
        if not (0 <= x <= house.W and 0 <= y <= house.H):
            return {"status": "rejected", "message": "point is outside the house"}
        return self._face_point(float(x), float(y), f"point ({x}, {y})")

    def _t_room_snapshot(self, room=None):
        target = room or self._pose()["room"]
        if target not in house.ROOMS:
            return {"status": "rejected", "message": f"unknown room: {target}"}
        move = self._t_go_to_room(target)
        if move["status"] != "ok":
            return move
        view = self.visible_items()
        scan = self._t_scan_obstacles()["data"]
        return {"status": "ok", "message": f"snapshot captured in {target}",
                "data": {"room": target, "pose": self._pose(), "visible_items": view, "scan": scan}}

    def _t_search_visible_object(self, name=None):
        visible = self.visible_items()
        if name:
            matches = [item for item in visible if item["label"] == name]
            return {"status": "ok", "message": f"{len(matches)} visible match(es) for {name}",
                    "data": {"name": name, "found": bool(matches), "matches": matches}}
        return {"status": "ok", "message": f"{len(visible)} visible item(s)",
                "data": {"count": len(visible), "items": visible}}

    def _t_safe_home(self):
        if self.start_pose is None:
            return {"status": "rejected", "message": "no start pose is available"}
        return self._walk_path(tuple(self.start_pose[:2]), "the safe start position")

    def _t_motion_stop_status(self):
        return {"status": "ok", "message": "motion stop status",
                "data": {"stopped": self.stopped, "fallen": self._pose()["fallen"],
                         "ready": not self.stopped and not self._pose()["fallen"],
                         "last_veto": self.last_veto}}

    def _t_look_around(self):
        """Turn in place through a full circle, collecting every house item seen at any heading (the camera FOV is only 61 deg,
        so one describe_view misses most of the room). Returns the robot to its starting heading. Each turn is guard-checked."""
        start_yaw = self._pose()["yaw_deg"]
        seen = {}                                                   # label -> nearest sighting
        headings = []
        def collect():
            p = self._pose()
            headings.append(p["yaw_deg"])
            for it in self.visible_items():
                prev = seen.get(it["label"])
                if prev is None or it["distance_m"] < prev["distance_m"]:
                    seen[it["label"]] = it
        collect()
        turned = 0
        for _ in range(6):                                          # 6 x 60 deg = 360 deg
            r = self._motion("turn_left_60")
            if r["status"] != "ok":
                # A turn was blocked/failed: report what we saw so far rather than forcing it.
                return {"status": "failed", "message": f"look_around stopped after {turned} deg: {r['message']}",
                        "data": {"items": sorted(seen.values(), key=lambda o: o["distance_m"]), "headings_deg": headings, "pose": self._pose()}}
            turned += 60
            collect()
        items = sorted(seen.values(), key=lambda o: o["distance_m"])
        room = self._pose()["room"]
        return {"status": "ok", "message": f"{len(items)} item(s) seen while turning full circle in the {room}",
                "data": {"items": items, "count": len(items), "room": room, "start_yaw_deg": start_yaw, "pose": self._pose()}}

    def _t_join_tv_watching(self):
        """Take a clear place beside the sofa and face the television."""
        spot = (1.6, 1.65)
        result = self._walk_path(spot, "a safe place beside the sofa to watch television")
        if result["status"] != "ok": return result
        tv = next(item for item in house.ITEMS if item["label"] == "television")
        facing = self._face_point(tv["x"], tv["y"], "the television")
        if facing["status"] != "ok": return facing
        return {"status": "ok", "message": "moved beside the sofa and faced the television",
                "data": {"television": "television", "pose": self._pose(),
                         "screen_bearing_error_deg": facing["data"]["bearing_error_deg"]}}

    def _face_point(self, x, y, label, tolerance=18):
        for _ in range(2):
            p = self._pose()
            bearing = _wrap(math.degrees(math.atan2(y - p["y"], x - p["x"])) - p["yaw_deg"])
            if abs(bearing) <= tolerance:
                return {"status": "ok", "data": {"bearing_error_deg": round(bearing, 1)}}
            for motion in self.turn_motions(bearing):
                result = self._motion(motion)
                if result["status"] != "ok": return result
        p = self._pose()
        bearing = _wrap(math.degrees(math.atan2(y - p["y"], x - p["x"])) - p["yaw_deg"])
        if abs(bearing) > tolerance:
            return {"status": "failed", "message": f"could not face {label}: {bearing:.1f} degree bearing error",
                    "data": {"pose": p, "bearing_error_deg": round(bearing, 1)}}
        return {"status": "ok", "data": {"bearing_error_deg": round(bearing, 1)}}
    def _brush_pass(self):
        """Count the selected floor attachment at the current pose without playing a hand-wiping motion."""
        p = self._pose()
        self._mark_coverage(p, p)
        room = self._pose()["room"]
        if room and room not in self.cleaning["rooms"]: self.cleaning["rooms"].append(room)
        return None

    def _t_clean(self, mode):
        if self.cleaning["paused"]:
            return {"status": "rejected", "message": "cleaning is paused; call resume_cleaning first", "data": self.clean_status()}
        self._set_cleaning_mode(mode)
        self._set_cleaning_active(True)
        try:
            self._brush_pass()
            self.cleaning["cells"] += 1
        finally:
            self._set_cleaning_active(False)
        return {"status": "ok", "message": f"{mode} brush pass complete in the {self._pose()['room']}", "data": self.clean_status()}

    def _set_cleaning_mode(self, mode):
        if mode not in (None, "vacuum", "mop"): raise ValueError(f"unknown cleaning brush mode {mode!r}")
        if mode is not None:
            self.cleaning["mode"] = mode

    def _set_cleaning_active(self, active):
        if not active:
            self.cleaning["active"] = False
            self.guard.brush = None
        self.nao.set_brush_mode(self.cleaning["mode"] if active else "off")
        self.cleaning["active"] = active
        self.guard.brush = (BRUSH_D, BRUSH_HALF_LEN, BRUSH_HALF_W) if active else None

    def _t_clean_room(self, room, pattern="full", mode=None):
        if self.cleaning["paused"]:
            return {"status": "rejected", "message": "cleaning is paused; call resume_cleaning first", "data": self.clean_status()}
        self._set_cleaning_mode(mode)
        already_swept = room in self.cleaning.setdefault("swept", [])
        coverage = self.coverage_report(pattern)["rooms"][room]
        if already_swept and coverage["ok"]:
            return {"status": "ok", "message": f"the {room.replace('_', ' ')} already meets {pattern} coverage",
                    "data": {"room": room, "pattern": pattern, "coverage": coverage, **self.clean_status()}}
        arrival = self._t_go_to_room(room)
        if arrival["status"] != "ok": return arrival
        self._set_cleaning_active(True)
        try:
            result = self._clean_room_passes(room, pattern)
        finally:
            self._set_cleaning_active(False)
        if result is not None: return result
        coverage = self.coverage_report(pattern)["rooms"][room]
        pct = "unknown" if coverage["covered"] is None else f"{round(100 * coverage['covered'])}%"
        required = round(100 * COVERAGE_OK[pattern])
        status = "ok" if coverage["ok"] else "failed"
        message = f"swept the {room.replace('_', ' ')} ({pct} floor coverage; requires {required}%)"
        return {"status": status, "message": message,
                "data": {"room": room, "pattern": pattern, "coverage": coverage, **self.clean_status()}}

    def _clean_room_passes(self, room, pattern):
        """The passes of one room clean (brush already down). quick: rows, plus offset row passes until the quick target is
        met. full: rows one plate width apart (what they leave is along walls and furniture, which another row pass would
        not reach), then the wall-edge pass, then the gap fill. -> None when done, else the result that ends the task."""
        result = self._sweep_room(room, pattern)
        for fraction in ((0.5, 0.25, 0.875, 0.375) if pattern == "quick" else ()):
            if result is not None or self.coverage_report(pattern)["rooms"][room]["ok"]: break
            result = self._sweep_room(room, pattern, offset=SWEEP_SPACING[pattern] * fraction)
        if result is None and pattern == "full":
            result = self._edge_pass(room)
        if result is None and pattern == "full":
            result = self._fill_gaps(room)
        return result

    def _t_clean_status(self):
        return {"status": "ok", "message": "cleaning status", "data": self.clean_status()}

    def _t_pause_cleaning(self):
        self.cleaning["paused"] = True
        return {"status": "ok", "message": "cleaning paused", "data": self.clean_status()}

    def _t_resume_cleaning(self):
        self.cleaning["paused"] = False
        return {"status": "ok", "message": "cleaning resumed", "data": self.clean_status()}

    def _t_clean_house(self, pattern="full", mode=None):
        """Sweep every room with the brush down: parallel rows (spacing from SWEEP_SPACING) inside the room, replanned around obstacles.
        Rows that cannot be reached are skipped and counted; the coverage grid says what was really cleaned."""
        if self.cleaning["paused"]:
            return {"status": "rejected", "message": "cleaning is paused; call resume_cleaning first", "data": self.clean_status()}
        self._set_cleaning_mode(mode)
        self._set_cleaning_active(True)
        try:
            for room in house.ROOMS:
                if room in self.cleaning.setdefault("swept", []) and self.coverage_report(pattern)["rooms"][room]["ok"]: continue
                r = self._sweep_room(room, pattern)
                if r is not None: return r
            for fraction in ((0.5, 0.25, 0.875, 0.375) if pattern == "quick" else ()):
                for room, report in self.coverage_report(pattern)["rooms"].items():
                    if report["ok"]: continue
                    r = self._sweep_room(room, pattern, offset=SWEEP_SPACING[pattern] * fraction)
                    if r is not None: return r
            if pattern == "full":
                for room in house.ROOMS:
                    r = self._edge_pass(room) or self._fill_gaps(room)
                    if r is not None: return r
        finally:
            self._set_cleaning_active(False)
        cov = self.coverage_report(pattern)
        incomplete = [room for room, report in cov["rooms"].items() if not report["ok"]]
        status = "failed" if incomplete else "ok"
        detail = f"; below coverage target: {', '.join(incomplete)}" if incomplete else ""
        return {"status": status, "message": f"house cleaning {'incomplete' if incomplete else 'complete'} ({pattern} sweep, {int(100 * (cov['house_covered'] or 0))}% of the free floor covered){detail}",
                "data": {**self.clean_status(), "coverage": cov, "skipped_sweep_points": self.sweep_skipped}}

    def _clean_walk(self, goal, label, **kw):
        """Walk between cleaning points with the brush down (the transit cleans too). When the guard vetoes the walk only
        because the brush PLATE would touch furniture (typically: the plate is tucked into a corner beside a chair and
        every first turn sweeps it into the chair), lift the brush, walk, and lower it again: the robot is not trapped
        and the rest of the room is still cleaned. Nothing is counted while the brush is up (_mark_coverage needs it down).
        (Until 2026-12-05 such a veto skipped every remaining sweep point of the room: kitchen quick sweep 19 %.)"""
        r = self._walk_path(goal, label, **kw)
        if (r["status"] != "vetoed" or not self.cleaning["active"] or self.stopped
                or "cleaning brush would hit" not in (r.get("message") or "")):
            return r
        self.brush_lifts = getattr(self, "brush_lifts", 0) + 1
        self._log({"event": "brush_lift", "label": label, "reason": r.get("message")})
        self._set_cleaning_active(False)
        try:
            r = self._walk_path(goal, f"{label} (brush lifted for the transit)", **kw)
        finally:
            self._set_cleaning_active(True)
        return r

    GAP_FILL_VISITS = 150
    GAP_STAND_TOL = 0.07                      # gap fill: a stand reached further off than this gets a second, precise approach
    EDGE_FRONT_GAP = 0.03                     # wall-edge pass: plate front this far from the wall face (the guard keeps >= 0.02)
    EDGE_STEP_LIMIT = 160                     # side steps per wall stretch at most (a 6 m wall needs about 95)
    EDGE_HEADING_TOL = 6.0                    # re-face the wall beyond this heading error (deg): the plate corner swings out

    def _bring_plate_over(self, cell, cx, cy, tries=5):
        """After walking to a stand the robot is up to 20 cm off it (a closer final approach is often refused by the guard
        beside a wall or furniture), and the plate (0.25 m wide) may then miss the cell.
        Measure where the cell lies under the robot and close the difference with short guarded steps (sideways first,
        then along), each followed by a brush pass. -> None, or the result that ends the task (fall, stop, error)."""
        blocked = set()                                   # short steps the guard refused at this cell
        for _ in range(tries):
            if cell in self.covered: return None
            p = self._pose(); a = math.radians(p["yaw_deg"])
            dx, dy = cx - p["x"], cy - p["y"]
            f = dx * math.cos(a) + dy * math.sin(a) - BRUSH_D          # cell relative to the plate centre
            l = -dx * math.sin(a) + dy * math.cos(a)
            wanted = []                                   # the larger miss first; the other axis if that step is refused
            if abs(l) > BRUSH_HALF_W - 0.03: wanted.append((abs(l) - BRUSH_HALF_W, "side_left_short" if l > 0 else "side_right_short"))
            if abs(f) > BRUSH_HALF_LEN - 0.03: wanted.append((abs(f) - BRUSH_HALF_LEN, "forward_short" if f > 0 else "backward_short"))
            moves = [mv for _, mv in sorted(wanted, reverse=True) if mv not in blocked]
            if not moves: return None
            # the measured short-step lengths (as at a table), not the conservative upper bounds: one short step, then the
            # pose is read back, so a step beside furniture is judged by what it really does
            m = self._motion(moves[0], reach_overrides=self.TABLE_SETTLE_REACH)
            if m["status"] != "ok":
                if self.stopped or self._pose()["fallen"] or m["status"] == "error": return m
                blocked.add(moves[0]); continue
            self._brush_pass()
        return None

    def _edge_pass(self, room):
        """Wall-edge pass along all four walls of the room. Rows and gap-fill stands keep the robot's body CLEAR_TIGHT from
        a wall, so the plate stops short of it. Here the robot faces the wall with the plate's front EDGE_FRONT_GAP from it
        and side-steps along every free stretch (where it may stand and the plate is clear of furniture), so the plate
        sweeps the strip along the wall. Stretches outside the room (doorways) or beside furniture are left to the gap
        fill. (Until 2026-12-05 only the south and north walls were edged; the east/west strips were left to gap fill.)
        -> None when done, else the result that ends the task."""
        (_, (x0, y0, x1, y1), _) = house.ROOMS[room]
        off = house.WALL_T / 2 + BRUSH_D + BRUSH_HALF_LEN + self.EDGE_FRONT_GAP
        boxes = self._boxes(); label = room.replace("_", " ")
        lines = (("x", y0 + off, -90.0, "south", x0, x1), ("x", y1 - off, 90.0, "north", x0, x1),
                 ("y", x0 + off, 180.0, "west", y0, y1), ("y", x1 - off, 0.0, "east", y0, y1))
        for axis, c, yaw, side_name, lo, hi in lines:
            ss = [lo + 0.25 + 0.05 * k for k in range(int((hi - lo - 0.5) / 0.05) + 1)]
            def pt(v): return (v, c) if axis == "x" else (c, v)
            good = [house.room_of(*pt(v)) == room and all(self.guard._gap(*pt(v), o) >= self.CLEAR_TIGHT for o in boxes)
                    and self._PLATE._plate_gap(*pt(v), math.radians(yaw), self.room, boxes, [])[0] >= BRUSH_MARGIN for v in ss]
            runs, cur = [], []
            for v, g in zip(ss, good):
                if g: cur.append(v)
                elif cur: runs.append(cur); cur = []
            if cur: runs.append(cur)
            for run in runs:
                if run[-1] - run[0] < 0.25: continue
                r = self._side_sweep(run[0], run[-1], c, yaw, f"the {side_name} wall of the {label}", axis=axis)
                if r is not None: return r
        return None

    def _side_sweep(self, xa, xb, ys, yaw, label, axis="x"):
        """Face `yaw` on the stand line (axis "x": the line y = ys, progress along x from xa to xb; axis "y": the line
        x = ys, progress along y) and side-step to xb, keeping the stand line (short forward/backward corrections) and the
        heading (re-face beyond 10 degrees). A guard veto or a step that makes no progress ends the stretch (it is counted as
        skipped); a fall, a stop or an error ends the task."""
        # the normal arrival tolerance: a precise final approach beside the wall is often refused, and the loop below brings
        # the robot onto the stand line with short steps anyway
        start = (xa, ys) if axis == "x" else (ys, xa)
        r = self._clean_walk(start, f"the start of the edge pass along {label}")
        if r["status"] != "ok":
            if self.stopped or self._pose()["fallen"] or r["status"] == "error": return r
            self.sweep_skipped += 1; return None
        left = math.radians(yaw + 90)
        along_left = math.cos(left) if axis == "x" else math.sin(left)     # side_left's component along the stretch
        side = "side_left" if (xb - xa) * along_left > 0 else "side_right"
        wall_dir = math.sin(math.radians(yaw)) if axis == "x" else math.cos(math.radians(yaw))
        toward = 1.0 if wall_dir > 0 else -1.0                               # +1: the wall is at +perpendicular
        prog, perp = ("x", "y") if axis == "x" else ("y", "x")
        fails, skip_correction = 0, False
        for _ in range(self.EDGE_STEP_LIMIT):
            if self.stopped: return {"status": "cancelled", "message": "cleaning cancelled", "data": self._pose()}
            p = self._pose()
            if (p[prog] - xb) * (1 if xb > xa else -1) >= -0.02: return None
            if abs(_wrap(yaw - p["yaw_deg"])) > self.EDGE_HEADING_TOL:
                f = self._face_heading(yaw, label)
                if f["status"] != "ok":
                    if self.stopped or self._pose()["fallen"]: return f
                    fails += 1
                    if fails >= 2: self.sweep_skipped += 1; return None
                continue
            drift = (ys - p[perp]) * toward                               # > 0: the robot is too far from the wall
            # asymmetric: the line leaves the plate only EDGE_FRONT_GAP from the wall, so drifting toward it is corrected early
            if (drift > 0.05 or drift < -0.015) and not skip_correction:
                m = self._motion("forward_short" if drift > 0 else "backward_short", reach_overrides=self.TABLE_SETTLE_REACH)
                if m["status"] == "vetoed":                  # beside the wall/furniture: keep the line we have, go on along
                    skip_correction = True; continue
            else:
                before = p[prog]; m = self._motion(side); skip_correction = False
                if m["status"] == "ok" and abs(self._pose()[prog] - before) < 0.01: m = {"status": "failed", "message": "no progress"}
            if m["status"] == "ok":
                fails = 0; continue
            if self.stopped or self._pose()["fallen"] or m["status"] == "error": return m
            if m["status"] == "vetoed" and "cleaning brush would hit" in (m.get("message") or "") and not fails:
                b = self._motion("backward_short", reach_overrides=self.TABLE_SETTLE_REACH)    # plate against the wall: back off
                if b["status"] == "ok": fails = 1; skip_correction = True; continue
            # one failure is retried after squaring up to the wall again; two in a row end the stretch
            fails += 1
            if fails >= 2: self.sweep_skipped += 1; return None
            f = self._face_heading(yaw, label)
            if f["status"] != "ok" and (self.stopped or self._pose()["fallen"]): return f
        return None

    GAP_FILL_STAND_BACK = (0.0, 0.08, 0.15)    # extra distance behind the usual stand (BRUSH_D from the cell), tried in order

    def _fill_gaps(self, room, max_visits=None):
        """Coverage gap fill after the rows and the edge pass: walk to a standable point the brush can reach the nearest
        uncleaned floor cell of `room` from, face the cell and make a brush pass. Rows keep clear of walls and skip
        pockets beside furniture; this pass reaches those edges and corners.
        Two rounds: the first tries the three nearest stands of each missed cell; the revisit round goes back to every
        cell still missed and tries the stands the first round did not (another side of the furniture, further back), so
        a cell is only given up after every stand it has was tried. A cell no stand reaches is not in the room's
        reachable set at all (_free_cells), so nothing unreachable is counted. The visit budget grows with the number of
        missed cells. -> None when done, else the result that ends the task."""
        cells = self._free_cells(); boxes = self._boxes()
        used_stands = {}                                   # cell -> stands already tried
        for round_no in (1, 2):
            tried = set()
            missing = [c for c, r in cells.items() if r == room and c not in self.covered]
            budget = max_visits or max(self.GAP_FILL_VISITS, 2 * len(missing))     # cell visits in this round
            while budget > 0:
                if self.stopped:
                    return {"status": "cancelled", "message": "cleaning cancelled", "data": self._pose()}
                p = self._pose()
                todo = [c for c, r in cells.items() if r == room and c not in self.covered and c not in tried]
                if not todo: break
                cell = min(todo, key=lambda c: math.hypot((c[0] + 0.5) * CELL - p["x"], (c[1] + 0.5) * CELL - p["y"]))
                tried.add(cell)
                cx, cy = (cell[0] + 0.5) * CELL, (cell[1] + 0.5) * CELL
                done_stands = used_stands.setdefault(cell, set())
                stands = sorted((math.hypot(sx - p["x"], sy - p["y"]), (sx, sy)) for sx, sy in self._brush_stands(cx, cy, room, boxes)
                                if (round(sx, 2), round(sy, 2)) not in done_stands)
                if not stands: continue
                if round_no == 2: self.gap_revisits = getattr(self, "gap_revisits", 0) + 1
                budget -= 1
                for _, (sx, sy) in stands[:3]:
                    done_stands.add((round(sx, 2), round(sy, 2)))
                    ended = self._gap_stand_pass(cell, cx, cy, sx, sy, room, boxes)
                    if ended is not None: return ended
                    if cell in self.covered: break               # else: try the next stand, from another side
        if not self.cleaning["active"]:
            self._lower_brush_where_clear(boxes, tries=6)       # the next room's rows clean with the brush down
        return None

    GAP_NEAR_STAND_M = 0.35                   # gap fill: a walk stopped this close to its stand still gets the pass

    def _plate_clear_over(self, x, y, yaw_deg, cx, cy, room, boxes):
        """True when, with the robot at (x, y) facing yaw_deg, the plate is clear of walls and furniture (BRUSH_MARGIN) and the
        cell centre (cx, cy) lies under it."""
        a = math.radians(yaw_deg); dx, dy = cx - x, cy - y
        f = dx * math.cos(a) + dy * math.sin(a) - BRUSH_D; l = -dx * math.sin(a) + dy * math.cos(a)
        if abs(f) > BRUSH_HALF_LEN or abs(l) > BRUSH_HALF_W: return False
        return self._PLATE._plate_gap(x, y, a, self.room, boxes, [])[0] >= BRUSH_MARGIN

    def _clear_headings(self, x, y, cx, cy, room, boxes, prefer=()):
        """Headings (deg) from (x, y) that put the cell centre (cx, cy) under the plate with the whole plate clear: the preferred
        ones first, then every 3 degrees across the angle over which the cell stays under the plate's width."""
        d = math.hypot(cx - x, cy - y)
        if not BRUSH_D - BRUSH_HALF_LEN <= d <= BRUSH_D + BRUSH_HALF_LEN: return []
        direct = math.degrees(math.atan2(cy - y, cx - x))
        span = math.degrees(math.asin(min(1.0, (BRUSH_HALF_W - 0.01) / max(d, 1e-6))))
        cands = list(prefer) + [direct + k * 3.0 for k in range(0, int(span / 3.0) + 1)] + \
                [direct - k * 3.0 for k in range(1, int(span / 3.0) + 1)]
        return [h for h in cands if self._plate_clear_over(x, y, h, cx, cy, room, boxes)]

    def _gap_stand_pass(self, cell, cx, cy, sx, sy, room, boxes):
        """One gap-fill stand (fix log #119). The walk to the stand cleans on the way (brush down, as before); a walk the guard
        stops because the plate would touch something is repeated with the brush lifted. At the stand the brush is lifted for
        the turn, and lowered only at a pose where the whole plate is clear (BRUSH_MARGIN) with the cell under it, so nothing
        is counted through a wall or a cupboard. The heading is searched across every angle that keeps the cell under the
        plate; when none is clear at the reached pose (the robot lands a few cm off a stand that sits at the clearance
        limit), short brush-up steps toward the stand are made and the search repeated. Before: the robot turned to one
        fixed heading with the plate down and the guard refused the turn or the last steps (kinematic model, bedroom: 8 of
        8 missed cells). -> None, or the result that ends the task (fall, stop, error)."""
        label = f"uncleaned spot ({cx:.1f}, {cy:.1f}) in the {room.replace('_', ' ')}"
        r = self._clean_walk((sx, sy), label, arrival_tolerance=0.2)
        if self.stopped or self._pose()["fallen"] or r["status"] == "error": return r
        if cell in self.covered: return None                    # cleaned on the way there
        lowered = False
        self._set_cleaning_active(False)
        try:
            p = self._pose()
            if r["status"] != "ok" or math.hypot(p["x"] - sx, p["y"] - sy) > self.GAP_STAND_TOL:
                r2 = self._walk_path((sx, sy), f"the stand for ({cx:.1f}, {cy:.1f}) (brush lifted)",
                                     arrival_tolerance=self.GAP_STAND_TOL)
                if self.stopped or self._pose()["fallen"] or r2["status"] == "error": return r2
            stand_heading = math.degrees(math.atan2(cy - sy, cx - sx))
            for _ in range(4):
                p = self._pose()
                if math.hypot(p["x"] - sx, p["y"] - sy) > self.GAP_NEAR_STAND_M: break
                for heading in self._clear_headings(p["x"], p["y"], cx, cy, room, boxes, prefer=(stand_heading,))[:4]:
                    faced = self._face_heading(heading, "the uncleaned spot", tolerance=self.EDGE_HEADING_TOL)
                    if faced["status"] != "ok":
                        if self.stopped or self._pose()["fallen"]: return faced
                        continue
                    q = self._pose()
                    if not self._plate_clear_over(q["x"], q["y"], q["yaw_deg"], cx, cy, room, boxes): continue
                    self._set_cleaning_active(True); lowered = True
                    self._brush_pass()
                    return self._bring_plate_over(cell, cx, cy)
                # no clear heading here: one short step toward the stand (brush up), then search again
                a = math.radians(p["yaw_deg"]); dx, dy = sx - p["x"], sy - p["y"]
                f, l = dx * math.cos(a) + dy * math.sin(a), -dx * math.sin(a) + dy * math.cos(a)
                if max(abs(f), abs(l)) < 0.02: break
                move = ("side_left_short" if l > 0 else "side_right_short") if abs(l) >= abs(f) else \
                       ("forward_short" if f > 0 else "backward_short")
                m = self._motion(move, reach_overrides=self.TABLE_SETTLE_REACH)
                if m["status"] != "ok":
                    if self.stopped or self._pose()["fallen"] or m["status"] == "error": return m
                    break
            self.sweep_skipped += 1
            return None
        finally:
            if not lowered and not self.stopped and not self._pose()["fallen"]:
                self._lower_brush_where_clear(boxes)

    def _lower_brush_where_clear(self, boxes, tries=3):
        """Put the brush back down for the rest of the cleaning job, but only at a pose where the whole plate is clear: if it
        is not, back off in short guarded steps (brush up) first. Coverage is never counted while the brush is up."""
        for _ in range(tries + 1):
            q = self._pose()
            if self._PLATE._plate_gap(q["x"], q["y"], math.radians(q["yaw_deg"]), self.room, boxes, [])[0] >= BRUSH_MARGIN:
                self._set_cleaning_active(True)
                return True
            m = self._motion("backward_short", reach_overrides=self.TABLE_SETTLE_REACH)
            if m["status"] != "ok" and (self.stopped or self._pose()["fallen"]): return False
        self.gap_brush_left_up = getattr(self, "gap_brush_left_up", 0) + 1
        self._log({"event": "brush_left_up", "pose": self._pose()})
        return False

    def _sweep_room(self, room, pattern, offset=0.0):
        """Sweep one room with the selected floor brush. -> None when done, else the result that ends the task."""
        step = SWEEP_SPACING[pattern]; fails = 0; (_, (x0, y0, x1, y1), _) = house.ROOMS[room]
        # quick: rows 0.5 m in from the walls with the planner's normal clearance. full: the first and last rows as close to the
        # walls as the robot may stand (CLEAR_TIGHT from the wall face), so with the end-of-row strokes and the edge pass the
        # plate reaches the floor along every wall.
        inset = 0.5 if pattern == "quick" else house.WALL_T / 2 + self.CLEAR_TIGHT + 0.01
        clear_wall, clear_item = (self.CLEAR, self.CLEAR + 0.1) if pattern == "quick" else (self.CLEAR_TIGHT, self.CLEAR_TIGHT + 0.05)
        rows, y, flip = [], y0 + inset + offset, False
        boxes = self._boxes()
        while y <= y1 - inset + 1e-9:
            xs = [x0 + inset + 0.25 * k for k in range(int((x1 - x0 - 2 * inset) / 0.25) + 1)] + [x1 - inset]
            ok = [not any(self.guard._gap(x, y, o) < (clear_wall if o.get("wall") else clear_item) for o in boxes) for x in xs]
            runs, cur = [], []                                   # stretches of the row that are free to stand on
            for x, good in zip(xs, ok):
                if good: cur.append(x)
                elif cur: runs.append(cur); cur = []
            if cur: runs.append(cur)
            runs = [r_ for r_ in runs if len(r_) >= 3]           # a short stretch is a pocket beside furniture: not worth walking into
            self.sweep_skipped += ok.count(False)
            for run in (runs[::-1] if flip else runs):
                ends = [(run[0], y), (run[-1], y)]; rows += ends[::-1] if flip else ends
            y += step; flip = not flip
        for pt in rows:
            r = self._clean_walk(pt, f"sweep point ({pt[0]:.1f}, {pt[1]:.1f}) in the {room.replace('_', ' ')}")
            if r["status"] == "ok": fails = 0; continue
            if self.stopped or self._pose()["fallen"] or r["status"] == "error": return r
            self.sweep_skipped += 1
            if r["status"] in ("rejected", "vetoed"): continue   # no safe path / too close to furniture for the guard: skip it
            fails += 1
            if fails >= 3: return {**r, "message": f"cleaning aborted in the {room}: 3 sweep points in a row failed ({r['message']})"}
        r = self._brush_pass()
        if r is not None: return r
        if room not in self.cleaning["swept"]: self.cleaning["swept"].append(room)
        self.cleaning["cells"] += 1
        return None

    def _t_clean_corners(self, room="all", mode=None):
        """Clean every corner of a room (or of the whole house): walk to a free point 0.5-0.8 m diagonally in from the corner, face the corner,
        make a pass with the selected floor attachment. Corners blocked by furniture are listed, not silently skipped."""
        if self.cleaning["paused"]:
            return {"status": "rejected", "message": "cleaning is paused; call resume_cleaning first", "data": self.clean_status()}
        self._set_cleaning_mode(mode)
        self._set_cleaning_active(True)
        done, blocked = self.cleaning.setdefault("corners", []), []
        try:
            for name, (_, (x0, y0, x1, y1), _) in house.ROOMS.items():
                if room not in ("all", name): continue
                for cx, cy in ((x0, y0), (x1, y0), (x1, y1), (x0, y1)):
                    tag = f"{name}@({cx:g},{cy:g})"
                    if tag in done: continue
                    sx, sy = 1 if cx == x0 else -1, 1 if cy == y0 else -1
                    spot = None
                    for d in (0.5, 0.6, 0.7, 0.8):
                        px, py = cx + sx * d, cy + sy * d
                        if not any(self.guard._gap(px, py, o) < self.CLEAR + (0.0 if o.get("wall") else 0.1) for o in self._boxes()): spot = (px, py); break
                    if spot is None: blocked.append(tag); continue
                    r = self._clean_walk(spot, f"the {name.replace('_', ' ')} corner ({cx:g}, {cy:g})")
                    if r["status"] != "ok":
                        if self.stopped or self._pose()["fallen"] or r["status"] == "error": return r
                        blocked.append(tag); continue
                    p = self._pose(); b = _wrap(math.degrees(math.atan2(cy - p["y"], cx - p["x"])) - p["yaw_deg"])
                    for m in (self.turn_motions(b) if abs(b) > 10 else ()):
                        r = self._run(m, [])
                        if r["status"] != "ok": return r
                    r = self._brush_pass()
                    if r is not None: return r
                    done.append(tag)
        finally:
            self._set_cleaning_active(False)
        msg = f"cleaned {len(done)} corner(s)" + (f"; blocked by furniture or no safe path: {', '.join(blocked)}" if blocked else "")
        return {"status": "ok" if done else "failed", "message": msg, "data": {**self.clean_status(), "corners_done": list(done), "corners_blocked": blocked}}

    def _t_clean_direction(self, direction, steps=1, mode=None):
        """Clean while moving in one direction with the brush down: forward and backward walk, left and right side-step."""
        if self.cleaning["paused"]:
            return {"status": "rejected", "message": "cleaning is paused; call resume_cleaning first", "data": self.clean_status()}
        self._set_cleaning_mode(mode)
        self._set_cleaning_active(True)
        try:
            if direction in ("forward", "backward"): r = self._repeat(direction, min(steps, 3 if direction == "backward" else 6))
            else:
                r = {"status": "ok"}
                for _ in range(steps):
                    r = self._motion("side_" + direction)
                    if r["status"] != "ok": break
        finally: self._set_cleaning_active(False)
        if r["status"] == "ok": r = {**r, "message": f"cleaned {steps} step(s) {direction} with the brush down; {r.get('message', '')}".strip()}
        return r

    # ---------------------------------------------------------------------------------------------------------- several targets in one job
    def _node(self, n, s, pattern, here):
        """One requested step as a plan node: where to stand, what to do there, and the condition that says it is done."""
        do = s.get("do", "visit")
        if "room" in s:
            kind, name, label = "room", s["room"], s["room"].replace("_", " ")
            spot, item = tuple(house.ROOMS[name][0][:2]), None
            words = {"visit": f"go to the {label}", "clean": f"sweep the {label} ({pattern})", "wave": f"go to the {label} and wave"}[do]
            if do == "clean": done = f"the brush has covered at least {int(COVERAGE_OK[pattern] * 100)}% of the {label} floor"
            else: done = f"robot inside the {label} and within 0.5 m of its entry point" + (", wave played" if do == "wave" else "")
        elif "object" in s:
            kind, name, label = "object", s["object"], s["object"].replace("_", " ")
            found = self._object_spot(name, here)
            spot, item = found if found else (None, None)
            words = {"visit": f"go to the {label}", "clean": f"clean beside the {label}", "wave": f"go to the {label} and wave"}[do]
            done = f"robot within 0.5 m of the spot beside the {label}" + (", brush pass done" if do == "clean" else ", wave played" if do == "wave" else "")
        else:
            kind, name = "point", (round(float(s["x"]), 2), round(float(s["y"]), 2)); label = f"({name[0]}, {name[1]})"
            spot, item = name, None
            words = {"visit": f"go to {label}", "clean": f"clean at {label}", "wave": f"go to {label} and wave"}[do]
            done = f"robot within 0.5 m of {label}" + (", brush pass done" if do == "clean" else ", wave played" if do == "wave" else "")
        return {"i": n, "kind": kind, "name": name, "do": do, "label": label, "spot": spot, "item": item, "action": words, "done_when": done}

    def _leg(self, a, b, cache):
        """Walking length from a to b on the house map (A*), or a straight-line estimate when the planner finds no path."""
        key = (round(a[0], 1), round(a[1], 1), round(b[0], 1), round(b[1], 1))
        if key not in cache:
            path = house.plan_path(a, b, self._boxes(), self.CLEAR) or house.plan_path(a, b, self._boxes(), self.CLEAR_TIGHT)
            cache[key] = sum(math.hypot(q[0] - p[0], q[1] - p[1]) for p, q in zip(path, path[1:])) if path else 2.0 * math.hypot(b[0] - a[0], b[1] - a[1]) + 2.0
        return cache[key]

    @staticmethod
    def _best_order(D, n, closed):
        """Shortest visiting order of nodes 1..n from node 0 (the robot), optionally ending back at node 0. Exact for n <= 8, else nearest
        neighbour improved by 2-opt."""
        cost = lambda o: sum(D[a][b] for a, b in zip((0,) + o, o)) + (D[o[-1]][0] if closed and o else 0.0)
        if n <= 8: return min(itertools.permutations(range(1, n + 1)), key=cost)
        left, o = set(range(1, n + 1)), []
        while left:
            nxt = min(left, key=lambda j: D[o[-1] if o else 0][j]); o.append(nxt); left.discard(nxt)
        o, better = tuple(o), True
        while better:
            better = False
            for i in range(n - 1):
                for j in range(i + 1, n):
                    cand = o[:i] + o[i:j + 1][::-1] + o[j + 1:]
                    if cost(cand) < cost(o) - 1e-9: o, better = cand, True
        return o

    def build_plan(self, steps, order="optimize", finish="stay", pattern="full") -> dict:
        """Break a request into ordered, checkable steps. Repeated steps are merged, a visit to a room that is also swept is dropped,
        steps with no safe route are reported, and the rest are ordered to keep the walking short (order = optimize) or kept as given."""
        self._ensure(); p = self._pose(); here = (p["x"], p["y"]); skipped, nodes, seen = [], [], set()
        swept = {s["room"] for s in steps if "room" in s and s.get("do") == "clean"}
        for n, s in enumerate(steps, 1):
            key = json.dumps(s, sort_keys=True)
            if key in seen: skipped.append({"i": n, "step": s, "why": "same as an earlier step"}); continue
            seen.add(key)
            if "room" in s and s.get("do", "visit") == "visit" and s["room"] in swept: skipped.append({"i": n, "step": s, "why": f"the {s['room']} is swept anyway"}); continue
            nd = self._node(n, s, pattern, here)
            if nd["spot"] is None: skipped.append({"i": n, "step": s, "why": f"no reachable free place next to a {nd['name']}"}); continue
            if house.plan_path(here, nd["spot"], self._boxes(), self.CLEAR) is None and house.plan_path(here, nd["spot"], self._boxes(), self.CLEAR_TIGHT) is None:
                skipped.append({"i": n, "step": s, "why": f"no safe path to {nd['label']}"}); continue
            nodes.append(nd)
        cache = {}; closed = finish == "start" and self.start_pose is not None
        pts = [here] + [nd["spot"] for nd in nodes]
        D = [[0.0 if a == b else self._leg(pts[a], pts[b], cache) for b in range(len(pts))] for a in range(len(pts))]
        given = tuple(range(1, len(nodes) + 1))
        best = self._best_order(D, len(nodes), closed) if order == "optimize" and len(nodes) > 1 else given
        length = lambda o: sum(D[a][b] for a, b in zip((0,) + o, o)) + (self._leg(pts[o[-1]], self.start_pose[:2], cache) if closed and o else 0.0)
        ordered, prev = [], 0
        for k in best:
            ordered.append({**nodes[k - 1], "leg_m": round(D[prev][k], 2)}); prev = k
        return {"order": order, "finish": "start" if closed else "stay", "pattern": pattern, "steps": ordered, "skipped": skipped,
                "walk_m": round(length(best), 1) if nodes else 0.0, "as_given_m": round(length(given), 1) if nodes else 0.0}

    def _plan_view(self, plan):
        return {**{k: v for k, v in plan.items() if k != "steps"},
                "saved_m": round(plan["as_given_m"] - plan["walk_m"], 1),
                "steps": [{"n": k, "request": s["i"], "do": s["action"], "stand_at": [round(s["spot"][0], 2), round(s["spot"][1], 2)], "walk_m": s["leg_m"],
                           "done_when": s["done_when"]} for k, s in enumerate(plan["steps"], 1)]}

    def _t_plan_tasks(self, steps, order="optimize", finish="stay", pattern="full"):
        """Plan only: the ordered steps, their completion conditions and the walking saved by ordering. The robot does not move."""
        plan = self.build_plan(steps, order, finish, pattern); v = self._plan_view(plan)
        return {"status": "ok" if plan["steps"] else "rejected", "message": f"{len(plan['steps'])} step(s), about {plan['walk_m']} m of walking"
                + (f" ({plan['as_given_m']} m in the order given)" if order == "optimize" and plan["as_given_m"] > plan["walk_m"] else "")
                + (f"; {len(plan['skipped'])} left out" if plan["skipped"] else ""), "data": v}

    def _step_met(self, nd):
        """Independent check of a step's completion condition from the pose and coverage, not from the tool's own status."""
        p = self._pose(); sx, sy = nd["spot"]; d = math.hypot(p["x"] - sx, p["y"] - sy)
        if nd["do"] == "clean" and nd["kind"] == "room":
            c = self.coverage_report(self._plan_pattern)["rooms"][nd["name"]]
            return bool(c["ok"]), f"{c['covered']} of the floor covered, need {COVERAGE_OK[self._plan_pattern]}"
        if nd["kind"] == "room": return p["room"] == nd["name"] and d <= 0.5, f"in the {p['room']}, {d:.2f} m from the entry point"
        return d <= 0.5, f"{d:.2f} m from the spot"

    def _do_step(self, nd):
        """Run one step with the same walking, guard and replanning as the single tools."""
        if nd["do"] == "clean" and nd["kind"] == "room":
            if nd["name"] in self.cleaning.setdefault("swept", []): return {"status": "ok", "message": f"the {nd['label']} was already swept"}
            self._set_cleaning_active(True)
            try:
                r = self._clean_room_passes(nd["name"], self._plan_pattern)
                return r if r is not None else {"status": "ok", "message": f"swept the {nd['label']}"}
            finally:
                self._set_cleaning_active(False)
        if nd["kind"] == "room": r = self._t_go_to_room(nd["name"])
        elif nd["kind"] == "object": r = self._reach_object(nd["spot"], nd["item"], nd["name"])
        else: r = self._walk_path(nd["spot"], nd["label"])
        if r["status"] != "ok" or nd["do"] == "visit": return r
        if nd["do"] == "clean":
            self._set_cleaning_active(True)
            try:
                self._brush_pass()
                self.cleaning["cells"] += 1
            finally:
                self._set_cleaning_active(False)
            return {**r, "message": f"{r['message']}; {self.cleaning['mode']} brush pass done"}
        w = self._motion("wave")
        return r if w["status"] == "ok" else w

    def _t_run_plan(self, steps, order="optimize", finish="stay", pattern="full"):
        """Plan the steps (see build_plan), then run them in order. A step that fails is reported and the plan goes on with the next one,
        unless the robot is stopped or has fallen. Each step is checked against its own completion condition afterwards."""
        if self.cleaning["paused"] and any(s.get("do") == "clean" for s in steps):
            return {"status": "rejected", "message": "cleaning is paused; call resume_cleaning first", "data": self.clean_status()}
        plan = self.build_plan(steps, order, finish, pattern)
        if not plan["steps"]: return {"status": "rejected", "message": "no step can be run: " + "; ".join(s["why"] for s in plan["skipped"]), "data": self._plan_view(plan)}
        self._plan_pattern = pattern; results, halted = [], False; m0 = self.motions
        self._dbg["plan"] = [{"n": k, "do": s["action"], "state": "waiting"} for k, s in enumerate(plan["steps"], 1)]
        for k, nd in enumerate(plan["steps"], 1):
            self._dbg["plan"][k - 1]["state"] = "running"; self._show()
            if halted: results.append({"n": k, "do": nd["action"], "status": "not run", "met": False, "detail": "an earlier step stopped the plan"}); self._dbg["plan"][k - 1]["state"] = "not run"; continue
            n0 = self.motions; r = self._do_step(nd); met, detail = self._step_met(nd) if r["status"] == "ok" else (False, r["message"])
            results.append({"n": k, "do": nd["action"], "status": r["status"], "met": bool(met), "detail": detail, "motions": self.motions - n0})
            self._dbg["plan"][k - 1]["state"] = "done" if met else "failed"
            if self.stopped or self._pose()["fallen"] or r["status"] == "error": halted = True
        if finish == "start" and not halted:
            r = self._t_return_to_start(); results.append({"n": len(results) + 1, "do": "return to the start", "status": r["status"], "met": r["status"] == "ok", "detail": r["message"]})
        self.cleaning["active"] = False; self.last_plan = {"steps": results}
        ok = sum(1 for r in results if r["met"]); total = len(results) + len(plan["skipped"])
        failed = [f"{r['do']} ({r['detail']})" for r in results if not r["met"]] + [f"step {s['i']} left out ({s['why']})" for s in plan["skipped"] if "earlier" not in s["why"] and "anyway" not in s["why"]]
        return {"status": "ok" if not failed else "failed",
                "message": f"{ok} of {total} step(s) completed in {self.motions - m0} motions" + (f"; not completed: {'; '.join(failed)}" if failed else ""),
                "data": {"steps": results, "plan": self._plan_view(plan), "pose": self._pose()}}

    def _t_return_to_start(self):
        if self.start_pose is None: return {"status": "rejected", "message": "no start pose is available"}
        result = self._walk_path(self.start_pose[:2], "the starting point")
        if result["status"] == "ok":
            self.cleaning["active"] = False
        return result

    STATION_SETTLE_STEPS = 8

    def _t_go_to_station(self):
        """Walk to the home station (house.HOME_STATION) along a guarded path, face into the room and close the last few
        centimetres onto the parking ring with short guarded steps. The robot walks there: no position is ever set."""
        st = house.HOME_STATION
        px, py = st["park"]
        walk = self._walk_path((px, py), "the home station", arrival_tolerance=0.12)
        if walk["status"] != "ok":
            return walk
        facing = self._face_heading(st["yaw"], "the home station")
        if facing["status"] != "ok":
            return facing
        steps = []
        for _ in range(self.STATION_SETTLE_STEPS):
            pose = self._pose()
            if abs(_wrap(st["yaw"] - pose["yaw_deg"])) > 11:
                facing = self._face_heading(st["yaw"], "the home station")
                if facing["status"] != "ok":
                    return facing
                continue
            h = math.radians(pose["yaw_deg"]); dx, dy = px - pose["x"], py - pose["y"]
            f, l = dx * math.cos(h) + dy * math.sin(h), -dx * math.sin(h) + dy * math.cos(h)
            if math.hypot(f, l) <= st["tolerance_m"]:
                break
            if abs(f) >= abs(l):
                motion = ("forward" if f > 0 else "backward") + ("" if abs(f) > 0.08 else "_short")
            else:
                motion = ("side_left" if l > 0 else "side_right") + ("" if abs(l) > 0.065 else "_short")
            r = self._motion(motion, reach_overrides=self.TABLE_SETTLE_REACH)
            steps.append(motion)
            if r["status"] == "vetoed":
                break
            if r["status"] != "ok":
                return {**r, "message": f"stopped settling onto the home station: {r['message']}"}
        pose = self._pose()
        off = math.hypot(px - pose["x"], py - pose["y"]); yaw_err = _wrap(st["yaw"] - pose["yaw_deg"])
        parked = off <= 0.08 and abs(yaw_err) <= 11
        data = {"pose": pose, "station": {"x": px, "y": py, "yaw_deg": st["yaw"]}, "offset_m": round(off, 3),
                "yaw_error_deg": round(yaw_err, 1), "settle_steps": steps}
        if not parked:
            return {"status": "failed", "message": f"reached the home station but stands {off:.2f} m / {yaw_err:.0f} deg off the parking ring",
                    "data": data}
        self.cleaning["active"] = False
        self._mem("position", room=pose["room"], x=pose["x"], y=pose["y"], yaw=pose["yaw_deg"], note="parked at the home station")
        return {"status": "ok", "message": f"parked at the home station, {off * 100:.0f} cm from the ring centre, facing into the room",
                "data": data}

    def _t_tour_house(self, finish="stay"):
        visited = []
        for room in house.ROOMS:
            result = self._t_go_to_room(room)
            pose = self._pose()
            if result["status"] != "ok" or pose["room"] != room or pose["fallen"]:
                status = result["status"] if result["status"] != "ok" else "failed"
                return {"status": status, "message": f"house tour stopped at {room}: {result['message']}",
                        "data": {"visited": visited, "pose": pose}}
            visited.append(room)
        if finish == "start":
            result = self._t_return_to_start()
            if result["status"] != "ok":
                return {"status": result["status"], "message": f"visited all rooms but could not return to start: {result['message']}",
                        "data": {"visited": visited, "pose": self._pose()}}
        return {"status": "ok", "message": f"visited {len(visited)} rooms" + (" and returned to the start" if finish == "start" else ""),
                "data": {"visited": visited, "finish": finish, "pose": self._pose()}}
    def _t_get_pose(self): return {"status": "ok", "message": "pose", "data": {**self._pose(), "house_m": list(self.room)}}

    def visible_items(self):
        x, y, yaw, _ = self.nao.pose(); out = []
        for it in house.ITEMS:
            dx, dy = it["x"] - x, it["y"] - y; d = math.hypot(dx, dy); b = _wrap(math.degrees(math.atan2(dy, dx)) - yaw)
            if d <= VIEW_RANGE and abs(b) <= FOV_DEG / 2 and not house.blocks_view(x, y, it["x"], it["y"]):
                out.append({"label": it["label"], "bearing_deg": round(b, 1), "distance_m": round(d, 2), "x": it["x"], "y": it["y"],
                            "room": house.room_of(it["x"], it["y"])})
        return sorted(out, key=lambda o: o["distance_m"])

    def _t_describe_view(self):
        out = self.visible_items()
        return {"status": "ok", "message": f"{len(out)} item(s) in view (bearing: left positive)", "data": out, "perception": "map"}

    def _t_look(self):
        png = self.nao.camera_png()
        if png is None: return {"status": "failed", "message": "no camera picture in this simulator (only in Webots)"}
        return {"status": "ok", "message": "camera picture from the NAO's top camera", "_image": base64.b64encode(png).decode(), "_mime": "image/png"}

    def _t_detect_objects(self):
        view = None
        if self.sim == "webots" and hasattr(self.nao, "camera_view"):
            try: view = self.nao.camera_view("CameraTop")     # the picture with the camera's measured pose
            except Exception: view = None
        png = view[0] if view else self.nao.camera_png()
        if png is None:
            return {"status": "failed", "message": "no camera picture in this simulator (only in Webots)"}
        from .camera_detection import CameraDetector
        if not hasattr(self, "_camera_detector"):
            self._camera_detector = CameraDetector()
        try:
            data = self._camera_detector.detect(png)
        except Exception as exc:
            return {"status": "error", "message": f"camera detection failed: {type(exc).__name__}: {exc}"}
        if view is not None:
            # scene representation (orbit_ros.nao.scene_graph): 3D only from the house map or a ray cast on its geometry,
            # room, relationships, track ids. Observed, not reached: nothing here moves the robot.
            try:
                from .scene_graph import SceneGraph
                if not hasattr(self, "_scene_graph"): self._scene_graph = SceneGraph()
                _png, w, h, fov, pos, R = view
                data = {**data, "scene": self._scene_graph.update(data["detections"], pos, R, w, h, fov, time.time()),
                        "camera_pose": {"position_m": [round(v, 4) for v in pos], "orientation": [round(v, 6) for v in R], "hfov_rad": round(fov, 5)}}
            except Exception as exc:
                data = {**data, "scene": None, "scene_error": f"{type(exc).__name__}: {exc}"}
        if self.sim == "webots":                       # evidence: the frame with the detector's own boxes (never raises)
            from orbit_ros import auto_evidence
            shot = auto_evidence.annotate_detection(png, data)
            if shot: data = {**data, "evidence_image": os.path.relpath(shot, auto_evidence.ROOT).replace("\\", "/")}
        return {"status": "ok", "message": f"{len(data['detections'])} image detection(s)", "data": data}

    def _t_set_led(self, device, value):
        if not self.nao.set_led(device, value):
            return {"status": "failed", "message": f"LED device {device!r} is unavailable"}
        return {"status": "ok", "message": f"LED command sent to {device}",
                "data": {"device": device, "value": value, "simulator": self.sim}}

    # whole-body activities (motion_library) ------------------------------------------------------------------------------
    ACTIVITY_SPACE = {"dance": 0.45, "tai_chi": 0.5, "sit_down": 0.35, "lie_down": 0.35}   # free radius needed around the robot (m)

    def _space_for(self, name, behind=0.0):
        """Free room for a whole-body routine: the robot origin (and, lying back, a point `behind` m behind it) must keep
        ACTIVITY_SPACE[name] from walls, furniture and no-go zones."""
        p = self._pose(); need = self.ACTIVITY_SPACE[name]; yaw = math.radians(p["yaw_deg"])
        points = [(p["x"], p["y"])] + ([(p["x"] - behind * math.cos(yaw), p["y"] - behind * math.sin(yaw))] if behind else [])
        for px, py in points:
            for box in self._boxes():
                if self.guard._gap(px, py, box) < need:
                    return f"not enough free space for {name.replace('_', ' ')} (needs {need} m from {box.get('label', 'an obstacle')})"
        return None

    def _routine(self, name):
        """Play one library routine and update the posture from what the body really did."""
        from .motion_library import ROUTINES
        routine = ROUTINES[name]
        if self.posture != routine.start:
            return {"status": "rejected", "message": f"{name.replace('_', ' ')} starts {routine.start.replace('_', ' ')}; "
                                                     f"the robot is {self.posture.replace('_', ' ')}"}
        try:
            result = self.nao.play_routine(routine, lambda: self.stopped)
        except ValueError as exc:
            return {"status": "rejected", "message": str(exc)}
        fell = result.pop("fell", False)
        measured = getattr(self.nao, "measured_posture", None)
        if result["status"] == "ok" and measured is not None and measured() != routine.end:
            # never trust the routine's intent: the body must really be in the posture it was meant to reach
            result = {"status": "failed", "message": f"{name.replace('_', ' ')} ended {measured().replace('_', ' ')} "
                                                     f"instead of {routine.end.replace('_', ' ')}", "data": result.get("data")}
            self.posture = measured()
        elif result["status"] == "ok":
            self.posture = routine.end
        elif fell:
            self.posture = self._lying_side()
        elif routine.lying:                         # interrupted between postures: only stand_up may continue from here
            self.posture = "sitting" if routine.end in ("sitting", "lying_back") or routine.start == "sitting" else self._lying_side()
        result["data"] = {**(result.get("data") or {}), "posture": self.posture}
        self._log({"event": "routine", "name": name, "status": result["status"], "posture": self.posture})
        return result

    def _lying_side(self):
        axes = getattr(self.nao, "body_axes", None)
        if axes is None: return "lying_back"
        up, forward = axes()
        if up >= 0.5: return "sitting"
        return "lying_front" if forward < 0 else "lying_back"

    def _t_dance(self):
        why = self._space_for("dance")
        return {"status": "vetoed", "message": why} if why else self._routine("dance")

    def _t_tai_chi(self):
        why = self._space_for("tai_chi")
        return {"status": "vetoed", "message": why} if why else self._routine("tai_chi")

    def _t_sit_down(self):
        why = self._space_for("sit_down", behind=0.25)
        return {"status": "vetoed", "message": why} if why else self._routine("sit_down")

    def _t_lie_down(self, experimental=True):
        """Lie down on the back: from standing it crouches first, then rolls back onto the floor. Experimental: getting up
        again from the back is not verified on this model, so stand_up may report that the robot is still lying."""
        if self.posture == "lying_back": return {"status": "ok", "message": "already lying down", "data": {"posture": self.posture}}
        why = self._space_for("lie_down", behind=0.45)
        if why: return {"status": "vetoed", "message": why}
        if self.posture == "standing":
            if self._pose()["fallen"]: return {"status": "rejected", "message": "the robot has fallen: call stand_up first"}
            r = self._routine("sit_down")
            if r["status"] != "ok": return r
        return self._routine("lie_down")

    def _t_stand_up(self):
        """Get up with real motions from wherever the body is: a fall on the front (Cyberbotics' StandUpFromFront), lying on
        the back (sit up, then stand), or sitting (stand from sit). Standing already: nothing to do. Never teleports."""
        if self.sim != "webots":                     # the kinematic test double has no joints: it stands in place
            p = self._pose(); self.nao.set_pose(p["x"], p["y"], p["yaw_deg"]); self.posture = "standing"
            return {"status": "ok", "message": "standing again", "data": self._pose()}
        self.posture = self.nao.measured_posture()          # plan the recovery from the body, not from what we believed
        steps = {"standing": [], "sitting": ["stand_from_sit"], "lying_back": ["sit_up", "stand_from_sit"],
                 "lying_front": ["stand_from_front", "stand_settle"]}[self.posture]
        if not steps:
            return {"status": "ok", "message": "already standing", "data": {**self._pose(), "posture": self.posture}}
        for name in steps:
            if name == "stand_settle":               # StandUpFromFront ends straight-legged: bend into the walk-ready stance
                from .motion_library import STAND, Routine
                result = self.nao.play_routine(Routine("stand_settle", "standing", "standing", [(1.5, STAND)], blend="segment",
                                                       balance=True), lambda: self.stopped)
                result.pop("fell", None)
                if result["status"] != "ok": return result
                continue
            result = self._routine(name)
            if result["status"] != "ok":
                hint = ("; getting up from the back is not solved for this model (8 live roll and sit-up trials on "
                        "2026-12-04 ended flat on the back): reset the robot with load_scene") if name == "sit_up" else ""
                return {**result, "message": f"could not get up: {result['message']}{hint}"}
        measured = self.nao.measured_posture()
        if measured != "standing":
            self.posture = measured
            return {"status": "failed", "message": f"could not get up: the robot is still {measured.replace('_', ' ')}",
                    "data": {**self._pose(), "posture": measured}}
        return {"status": "ok", "message": "standing again", "data": {**self._pose(), "posture": self.posture}}

    def _t_stop_robot(self): self.stopped = True; return {"status": "ok", "message": "stopped: every motion is refused until load_scene"}

    def clean_status(self):
        self._ensure()
        return {**self.cleaning, "progress_rooms": len(self.cleaning.get("swept", self.cleaning["rooms"])), "total_rooms": len(house.ROOMS)}

    # ---------------------------------------------------------------------------------------------------------- walking to places
    CLEAR = ROBOT_R + MARGIN + 0.10          # planner clearance: wider than the guard's, so a step that drifts a little is not vetoed
    CLEAR_TIGHT = ROBOT_R + MARGIN + 0.03    # used only when no path exists with CLEAR
    # With the brush out, route corners (where the robot turns) need room for the plate's swept circle: radius 0.51 m.
    CLEAR_BRUSH = math.hypot(BRUSH_D + BRUSH_HALF_LEN, BRUSH_HALF_W) + BRUSH_MARGIN + 0.02
    # Turn motions: 20 (the 40-degree clip at half amplitude), 40, 60 and 180 degrees; one or two give every multiple of 20, so the
    # heading error is <= 10 deg. A 20-degree fix is one motion (it was 60 left + 40 right: the walk swung past and back).
    TURNS = {20: ("turn_left_20",), 40: ("turn_left_40",), 60: ("turn_left_60",), 80: ("turn_left_40", "turn_left_40"),
             100: ("turn_left_60", "turn_left_40"), 120: ("turn_left_60", "turn_left_60"), 140: ("turn_left_180", "turn_right_40"),
             160: ("turn_left_180", "turn_right_20"), 180: ("turn_left_180",)}

    @classmethod
    def turn_motions(cls, bearing):
        """Motions that turn the robot by the multiple of 20 degrees closest to `bearing` (left positive)."""
        t = int(round(_wrap(bearing) / 20.0)) * 20
        if t == 0: return ()
        if t > 0 or t == -180: return cls.TURNS[abs(t)]
        flip = {"turn_left_20": "turn_right_20", "turn_right_20": "turn_left_20", "turn_left_40": "turn_right_40", "turn_left_60": "turn_right_60", "turn_right_40": "turn_left_40", "turn_right_60": "turn_left_60",
                "turn_left_180": "turn_left_180"}
        return tuple(flip[m] for m in cls.TURNS[-t])

    def _boxes(self):
        return self.known_obstacles() + [{"x": z["x"], "y": z["y"], "sx": 2 * z["r"], "sy": 2 * z["r"]} for z in self.zones]

    def _plan(self, goal, start=None, clearance_by_label=None):
        p = self._pose(); start = start or (p["x"], p["y"])
        obstacles = self._boxes()
        if self.guard.brush is not None:
            path = house.plan_path(start, goal, obstacles, self.CLEAR_BRUSH, clearance_by_label=clearance_by_label)
            if path is not None: return path
        return (house.plan_path(start, goal, obstacles, self.CLEAR, clearance_by_label=clearance_by_label)
                or house.plan_path(start, goal, obstacles, self.CLEAR_TIGHT,
                                   clearance_by_label=clearance_by_label))

    def _walk_path(self, goal, label, deadline=None, arrival_tolerance=0.3, clearance_overrides=None):
        """Plan and walk to goal; the lower head camera watches the path for the whole walk and is switched off after."""
        frames0 = self.vision_frames
        try:
            r = self._walk_path_planned(goal, label, deadline, arrival_tolerance, clearance_overrides)
        finally:
            if hasattr(self.nao, "floor_camera_off"): self.nao.floor_camera_off()
        if self.vision_frames > frames0:
            r["vision"] = {"frames": self.vision_frames - frames0, "sonar_echoes_dismissed_by_camera": self.dismissed_echoes,
                           "camera_obstacles": [d for d in self.detections if d["label"] == "unknown obstacle (camera)"][-5:]}
        return r

    def _walk_path_planned(self, goal, label, deadline=None, arrival_tolerance=0.3, clearance_overrides=None):
        trail, replans, motion_limit = [], 0, 0
        self._falls = 0
        self._dbg.update(target={"label": label, "x": round(float(goal[0]), 2), "y": round(float(goal[1]), 2)}, route=[], next=None)
        while True:
            if deadline is not None and time.monotonic() >= deadline:
                return {"status": "failed", "message": f"time budget expired while walking to {label}",
                        "data": self._pose(), "trail": trail}
            path = self._plan(goal, clearance_by_label=clearance_overrides)
            echoes = [o for o in self.sonar_obs if o["label"] != "unknown obstacle (camera)"]
            if path is None and echoes:
                # A sonar echo may be false (the wide beam): forget echoes before giving up. Camera sightings were seen
                # standing on the floor in several frames: they stay until they expire.
                self.sonar_obs = [o for o in self.sonar_obs if o not in echoes]
                path = self._plan(goal, clearance_by_label=clearance_overrides)
            if path is None:
                self._log({"event": "route", "target": self._dbg["target"], "route": None, "replans": replans, "why": "no safe path"})
                seen = [o for o in self.sonar_obs if o["label"] == "unknown obstacle (camera)"]
                why = (f"; the camera sees an unmapped obstacle at ({seen[-1]['x']}, {seen[-1]['y']}) blocking the way" if seen else "")
                return {"status": "rejected", "message": f"no safe path to {label} on the house map (walls, furniture, no-go zones){why}", "data": self._pose(), "trail": trail}
            self._dbg["route"] = [(round(x, 2), round(y, 2)) for x, y in path]
            self._log({"event": "route", "target": self._dbg["target"], "route": self._dbg["route"], "replans": replans})
            pose = self._pose()
            remaining_limit = self._motion_limit((pose["x"], pose["y"]), path[1:])
            motion_limit = max(motion_limit, len(trail) + remaining_limit)
            r = self._follow(path[1:], trail, max_motions=motion_limit, deadline=deadline, arrival_tolerance=arrival_tolerance,
                             clearance_overrides=clearance_overrides)
            if r is None:
                if deadline is not None and time.monotonic() >= deadline:
                    return {"status": "failed", "message": f"time budget expired while walking to {label}",
                            "data": self._pose(), "trail": trail}
                return {"status": "ok", "message": f"reached {label} after {len(trail)} motions", "data": self._pose(), "trail": trail, "waypoints": path,
                        "goal": (goal[0], goal[1], 0.45), "replans": replans}
            if r["status"] in ("failed", "vetoed") and ("blocked" in r["message"] or r["status"] == "vetoed") and replans < 6:
                replans += 1; self.replans += 1; self.replan_log.append(r["message"]); del self.replan_log[:-20]
                self._log({"event": "replan", "target": self._dbg["target"], "n": replans, "reason": r["message"], "pose": self._pose(), **self._obstacle_view()})
                if r["status"] == "vetoed" and replans >= 2: self._run("backward", trail)      # back away from the obstacle, then plan again
                continue                                             # a bump or sonar detection added an obstacle, or a step drifted: plan again from here
            if (r["status"] == "failed" and "degrees instead of" in r["message"] and replans < 6
                    and not self._pose()["fallen"] and not self.stopped):
                # A turn that came out short with the robot upright (fix log #78). Live twice at the same spot, about 10 cm
                # from the corner of the 4 mm station deck (#51: 0.1 of -20 degrees; 8 Dec, carrying a box: -9.7 of -20):
                # a sweeping sole catches the deck's edge. One guarded step back frees the feet; then plan again from the
                # measured pose (the turn is repeated by the path follower, never assumed).
                replans += 1; self.replans += 1; self.replan_log.append(r["message"]); del self.replan_log[:-20]
                self._log({"event": "replan", "target": self._dbg["target"], "n": replans, "reason": r["message"],
                           "recovery": "short turn: step back, plan again", "pose": self._pose()})
                back = self._run("backward", trail)
                if back["status"] in ("ok", "failed", "vetoed") and not self._pose()["fallen"]:
                    continue
            r["message"] = f"stopped on the way to {label} after {len(trail)} motions: {r['message']}"; r["trail"] = trail; r["goal"] = (goal[0], goal[1], 0.45); r["replans"] = replans; return r

    def _run(self, motion, trail, clearance_overrides=None, reach_overrides=None):
        """One motion for the path follower. A fall is recovered (stand_up) up to 3 times per walk, so a stumble does not end the job."""
        if self.stopped:
            return {"status": "cancelled", "message": "task cancelled at a safe motion boundary", "data": self._pose()}
        r = self._motion(motion, clearance_overrides=clearance_overrides, reach_overrides=reach_overrides)
        trail.append(motion)
        backs = 0
        while (r["status"] == "vetoed" and motion in TURN_DEG and "cleaning brush" in r["message"] and backs < 2
               and not self.stopped):
            # The plate would swing into a wall or furniture: step back (guarded like every step) to make room, then turn.
            back = self._motion("backward", clearance_overrides=clearance_overrides)
            trail.append("backward"); backs += 1
            if back["status"] != "ok": break
            r = self._motion(motion, clearance_overrides=clearance_overrides, reach_overrides=reach_overrides)
            trail.append(motion)
        if r["status"] == "failed" and "fell" in r["message"] and self._falls < 3:
            self._falls += 1; self._t_stand_up(); return {"status": "ok", "message": "recovered from a fall", "data": self._pose()}
        return r

    @staticmethod
    def _motion_limit(start, waypoints):
        points = [start] + list(waypoints)
        distance = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(points, points[1:]))
        return int(max(120, 60 + 25 * distance))

    def _follow(self, waypoints, trail, max_motions=None, deadline=None, arrival_tolerance=0.3,
                clearance_overrides=None, reach_overrides=None):
        """Walk to each waypoint: turn toward it (to within 10 degrees), walk one cycle, re-read the pose. None = arrived.
        Every motion still goes through _motion, so the guard checks each one. The motion limit grows with the route (a drifting real
        NAO needs about 10 motions per metre) and stops a walk that goes in circles."""
        if max_motions is None:
            p0 = self._pose()
            max_motions = self._motion_limit((p0["x"], p0["y"]), waypoints)
        i = 0
        steered = set()  # Avoid oscillating around the same waypoint.
        while i < len(waypoints):
            if deadline is not None and time.monotonic() >= deadline:
                return {"status": "failed", "message": "time budget expired"}
            wx, wy = waypoints[i]; last = i == len(waypoints) - 1
            self._dbg["next"] = (round(wx, 2), round(wy, 2))
            if len(trail) >= max_motions: return {"status": "failed", "message": f"more than {max_motions} motions"}
            p = self._pose(); dx, dy = wx - p["x"], wy - p["y"]; d = math.hypot(dx, dy)
            if d <= (arrival_tolerance if last else 0.25): i += 1; continue
            if last and arrival_tolerance < 0.3 and d < 0.12:
                # A precise approach this close would overshoot with a full walking cycle; the caller's guarded
                # settle steps (_settle_front) close the remaining gap.
                i += 1; continue
            b = _wrap(math.degrees(math.atan2(dy, dx)) - p["yaw_deg"])
            # Turn only when walking on would really miss the waypoint: a far waypoint tolerates the walk's drift, and a
            # near one is skipped when the sideways miss stays inside its arrival radius. Each 20-degree fix used to cost two
            # turn motions (60 left + 40 right), so correcting small errors made the walk zigzag.
            miss = abs(d * math.sin(math.radians(b)))
            miss_ok = abs(b) < 30 and miss <= (0.12 if not last else min(0.12, arrival_tolerance * 0.5))
            turns = self.turn_motions(b) if abs(b) > (25 if d > 1.2 else 10) and not miss_ok else ()
            if turns:
                for m in turns:
                    if deadline is not None and time.monotonic() >= deadline:
                        return {"status": "failed", "message": "time budget expired"}
                    r = self._run(m, trail)
                    if r["status"] != "ok": return r
                continue
            why = self.guard.check("forward", (p["x"], p["y"], p["yaw_deg"]), self.room,
                                   self.known_obstacles(), self.zones, clearance_overrides, reach_overrides)
            if why and d <= REACH["forward"][0] + 0.2:
                if not last and i not in steered:
                    target = math.degrees(math.atan2(dy, dx))
                    alternatives = []
                    for motion, delta in (("turn_left_40", 40), ("turn_right_40", -40),
                                          ("turn_left_60", 60), ("turn_right_60", -60)):
                        yaw = p["yaw_deg"] + delta
                        error = abs(_wrap(target - yaw))
                        if error < 80 and not self.guard.check(
                                "forward", (p["x"], p["y"], yaw), self.room, self.known_obstacles(), self.zones,
                                clearance_overrides, reach_overrides):
                            alternatives.append((error, motion))
                    if alternatives:
                        steered.add(i)
                        r = self._run(min(alternatives)[1], trail, clearance_overrides, reach_overrides)
                        if r["status"] != "ok": return r
                        if deadline is not None and time.monotonic() >= deadline:
                            return {"status": "failed", "message": "time budget expired"}
                        if len(trail) >= max_motions:
                            return {"status": "failed", "message": f"more than {max_motions} motions"}
                        r = self._run("forward", trail, clearance_overrides, reach_overrides)
                        if r["status"] != "ok": return r
                        continue
                if last and arrival_tolerance < 0.3:                  # a precise approach (table manipulation) must really arrive
                    # Heading off the waypoint by less than the walk's turn threshold can point the step's reach at nearby
                    # furniture although the waypoint itself is clear (fix log #126, live slot_layout3 9 Dec: 0.123 m from the
                    # pre-position, heading 17.5 deg right of it, both steps vetoed by the washing machine; after a 20 deg turn
                    # toward it the short step passes). Turn toward the waypoint once, only when the turn and the short step
                    # after it both pass the guard. A short step that is already safe comes first (fix log #138, live 14 Dec:
                    # the turn led from a heading where it was safe to one where it was vetoed).
                    short_blocked = self.guard.check("forward_short", (p["x"], p["y"], p["yaw_deg"]), self.room,
                                                     self.known_obstacles(), self.zones, clearance_overrides, reach_overrides)
                    if short_blocked and i not in steered:
                        # under 10 deg off the nearest multiple of 20 is 0: then one 20 deg turn toward it (live
                        # return_check2 9 Dec: 9.7 deg off, 0.142 m short; after turn_left_20 forward_short passes)
                        turns = self.turn_motions(b) or (self.turn_motions(math.copysign(20.0, b)) if abs(b) >= 5 else ())
                        yaw, blocked = p["yaw_deg"], not turns
                        for m in turns:
                            blocked = blocked or bool(self.guard.check(m, (p["x"], p["y"], yaw), self.room,
                                                                       self.known_obstacles(), self.zones))
                            yaw += TURN_DEG[m]
                        if not blocked and not self.guard.check("forward_short", (p["x"], p["y"], yaw), self.room,
                                                                self.known_obstacles(), self.zones, clearance_overrides,
                                                                reach_overrides):
                            steered.add(i)
                            for m in turns:
                                r = self._run(m, trail, clearance_overrides, reach_overrides)
                                if r["status"] != "ok": return r
                            continue
                        # The robot already faces the waypoint (or the turn toward it is vetoed) and the line itself is
                        # blocked: one 20 deg turn to either side, then the short step, when both pass the guard and the step
                        # still ends closer to the waypoint (fix log #141, live 14 Dec: 0.148 and 0.133 m short of table 3).
                        options = []
                        for m in ("turn_left_20", "turn_right_20"):
                            yaw = p["yaw_deg"] + TURN_DEG[m]
                            left = math.hypot(dx - self.SHORT_STEP_M * math.cos(math.radians(yaw)),
                                              dy - self.SHORT_STEP_M * math.sin(math.radians(yaw)))
                            if (left < d - 0.02
                                    and not self.guard.check(m, (p["x"], p["y"], p["yaw_deg"]), self.room,
                                                             self.known_obstacles(), self.zones)
                                    and not self.guard.check("forward_short", (p["x"], p["y"], yaw), self.room,
                                                             self.known_obstacles(), self.zones, clearance_overrides,
                                                             reach_overrides)):
                                options.append((round(left, 2), m != "turn_left_20", m))
                        if options:
                            steered.add(i)
                            for m in (min(options)[2], "forward_short"):
                                r = self._run(m, trail, clearance_overrides, reach_overrides)
                                if r["status"] != "ok": return r
                            continue
                    # A full step's 0.4 m reach can poke past the stance toward nearby furniture; a short step may still fit.
                    if not short_blocked:
                        r = self._run("forward_short", trail, clearance_overrides, reach_overrides)
                        if r["status"] != "ok": return r
                        continue
                    return {"status": "failed", "message": f"cannot safely reach the final waypoint: {why}",
                            "data": p}
                i += 1; continue                                     # a full step would overshoot: this waypoint is as close as is safe
            if deadline is not None and time.monotonic() >= deadline:
                return {"status": "failed", "message": "time budget expired"}
            run = (self._straight_run((p["x"], p["y"]), waypoints, i, arrival_tolerance)
                   if self.LONG_STRIDE_LOOKAHEAD else d)
            gait = self._gait_for(p, run, b, last, arrival_tolerance, clearance_overrides, reach_overrides)
            r = self._run(gait, trail, clearance_overrides, reach_overrides)
            if r["status"] != "ok": return r
        return None

    SHORT_STEP_M = 0.042         # measured length of forward_short (table_manipulation.SETTLE_STEPS)
    LONG_STRIDE_MIN_M = 0.9      # the long stride only when at least this much straight walking remains to the waypoint
    STRAIGHT_RUN_LATERAL_M = 0.05  # waypoints within this of the line from the robot count as the same straight run
    LONG_STRIDE_LOOKAHEAD = False  # off until validated live (tools/live/speed_benchmark_live.py --walk); then on

    @classmethod
    def _straight_run(cls, xy, waypoints, i, arrival_tolerance=0.3):
        """Straight distance the robot can walk from `xy` through waypoints[i], waypoints[i+1], ... while they all lie
        within STRAIGHT_RUN_LATERAL_M of one line from the robot (speed, 9 Dec). In narrow places the planner keeps a
        waypoint every 0.1 m (its shortcut needs extra room), so the distance to the next waypoint alone was rarely the
        LONG_STRIDE_MIN_M the long stride needs, even on a long straight stretch. Only the choice of stride uses this; the
        heading checks still use the next waypoint. A precise final approach (arrival_tolerance < 0.3) is not extended
        into: its last waypoint ends the run."""
        x, y = xy
        wx, wy = waypoints[i]
        best = math.hypot(wx - x, wy - y)
        last_k = len(waypoints) - 1
        for k in range(i + 1, len(waypoints)):
            if k == last_k and arrival_tolerance < 0.3:
                break
            ex, ey = waypoints[k]
            L = math.hypot(ex - x, ey - y)
            if L <= best: break
            ux, uy = (ex - x) / L, (ey - y) / L
            if any(abs((qx - x) * uy - (qy - y) * ux) > cls.STRAIGHT_RUN_LATERAL_M for qx, qy in waypoints[i:k]):
                break
            best = L
        return best

    def _gait_for(self, p, d, bearing, last, arrival_tolerance, clearance_overrides=None, reach_overrides=None):
        """Adaptive pace for the next forward stride. Carrying a box or the precise final approach to a table: the normal
        stride at normal speed (the validated manipulation gait). Open, straight and long: the long stride, if the guard
        clears its longer reach (the camera and sonar look before it is played, as for every stride). Otherwise the
        normal stride played briskly (1.2x)."""
        careful = self._carry_state is not None or (last and arrival_tolerance < 0.3 and d < 1.0)
        if hasattr(self.nao, "set_pace"): self.nao.set_pace(not careful)
        if careful or d < self.LONG_STRIDE_MIN_M or abs(bearing) > 10:
            return "forward"
        # Live: the long-stride clip played from a standing start (first motion of a walk, or after a turn) tipped the
        # robot over at once, twice at the same spot; after a normal stride it is stable. Only continue a walking rhythm.
        previous = (getattr(self.nao, "_last_motion_end", None) or (None,))[0]
        if previous not in ("forward", "forward_long"):
            return "forward"
        if self.guard.check("forward_long", (p["x"], p["y"], p["yaw_deg"]), self.room, self.known_obstacles(), self.zones,
                            clearance_overrides, reach_overrides):
            return "forward"
        return "forward_long"

    def _t_go_to(self, x, y):
        w, h = self.room
        if not (ROBOT_R <= x <= w - ROBOT_R and ROBOT_R <= y <= h - ROBOT_R):
            return {"status": "rejected", "message": f"({x}, {y}) is outside the house (house {w} x {h} m)"}
        return self._walk_path((float(x), float(y)), f"({x}, {y})")

    def _t_go_to_room(self, room): return self._walk_path(house.ROOMS[room][0][:2], f"the {room.replace('_', ' ')}")

    @staticmethod
    def footprint(item):
        """Box around an item and the furniture it stands on or touches (a television on its stand, a desk and its chair)."""
        x1, y1, x2, y2 = item["x"] - item["sx"] / 2, item["y"] - item["sy"] / 2, item["x"] + item["sx"] / 2, item["y"] + item["sy"] / 2
        for o in house.ITEMS:
            if not o["obstacle"] or o is item: continue
            if o["x"] - o["sx"] / 2 - 0.1 < x2 and o["x"] + o["sx"] / 2 + 0.1 > x1 and o["y"] - o["sy"] / 2 - 0.1 < y2 and o["y"] + o["sy"] / 2 + 0.1 > y1:
                x1, y1 = min(x1, o["x"] - o["sx"] / 2), min(y1, o["y"] - o["sy"] / 2)
                x2, y2 = max(x2, o["x"] + o["sx"] / 2), max(y2, o["y"] + o["sy"] / 2)
        return (x1 + x2) / 2, (y1 + y2) / 2, x2 - x1, y2 - y1

    def _object_spot(self, name, start=None):
        """The reachable free point beside the nearest item with that name (same room, in sight of it) with the shortest path from `start`
        (default: where the robot stands). -> (spot, item) or None."""
        p = self._pose(); start = start or (p["x"], p["y"]); best = None
        for it in sorted((i for i in house.ITEMS if i["label"] == name), key=lambda i: math.hypot(i["x"] - start[0], i["y"] - start[1])):
            for clearance in (self.CLEAR, self.CLEAR_TIGHT):
                # Prefer a spot with planner clearance before accepting a tight route that the motion guard may veto.
                for cx, cy, sx, sy, pad in ((it["x"], it["y"], it["sx"], it["sy"], self.CLEAR + 0.1), (*self.footprint(it), self.CLEAR + 0.1)):
                    ex, ey = sx / 2 + pad, sy / 2 + pad
                    for k in range(28):                              # points on a rectangle around the box
                        t = k / 7.0; side, f = int(t), t - int(t)
                        gx, gy = [(cx - ex + 2 * ex * f, cy - ey), (cx + ex, cy - ey + 2 * ey * f), (cx + ex - 2 * ex * f, cy + ey), (cx - ex, cy + ey - 2 * ey * f)][side]
                        if house.room_of(gx, gy) != house.room_of(it["x"], it["y"]) or house.blocks_view(gx, gy, it["x"], it["y"]): continue
                        path = house.plan_path(start, (gx, gy), self._boxes(), clearance)
                        if path is None: continue
                        length = sum(math.hypot(b[0] - a_[0], b[1] - a_[1]) for a_, b in zip(path, path[1:]))
                        gap = math.hypot(max(abs(gx - it["x"]) - it["sx"] / 2, 0.0), max(abs(gy - it["y"]) - it["sy"] / 2, 0.0))
                        score = length + 4 * gap                         # prefer a spot close to the item itself, then a short walk
                        if best is None or score < best[0]: best = (score, (gx, gy), it)
                    if best: break
                if best: break
            if best: break
        return (best[1], best[2]) if best else None

    # Top camera as measured in Webots: 640 x 480 frames, horizontal field of view FOV_DEG, about 0.51 m above the floor
    # when standing. Used to choose where to stand so the camera frames a whole item (go_to_object distance="view").
    TOP_CAMERA_H_M = 0.51
    TOP_CAMERA_ASPECT = 480 / 640
    VIEW_MIN_FROM_FACE_M, VIEW_MAX_FROM_FACE_M = 0.7, 3.0

    @classmethod
    def view_distance(cls, width, height):
        """Distance from the near face of an item at which the top camera frames it: its width inside the horizontal field
        of view, its top inside the vertical one (up to 2.2 m away for tall items) and its foot on the floor in view; 10 %
        margin. -> metres."""
        hh = math.radians(FOV_DEG) / 2
        vh = math.atan(math.tan(hh) * cls.TOP_CAMERA_ASPECT)
        d_width = (width / 2) / math.tan(hh)
        d_top = max(0.0, height - cls.TOP_CAMERA_H_M) / math.tan(vh)
        d_foot = cls.TOP_CAMERA_H_M / math.tan(vh)
        return min(cls.VIEW_MAX_FROM_FACE_M, 1.1 * max(d_width, min(d_top, 2.2), d_foot))

    VIEW_OCCLUDER_MIN_H_M = 0.45      # furniture at least this tall hides what is behind it from the 0.51 m camera

    @classmethod
    def _view_occluded(cls, x, y, item):
        """True when another piece of furniture at least VIEW_OCCLUDER_MIN_H_M tall stands on the line from (x, y) to the
        item's centre. Furniture the item stands on (a television on its stand) is part of the view; a neighbour that only
        touches it (the armchair beside the sofa) still hides it."""
        dx, dy = item["x"] - x, item["y"] - y
        for o in house.ITEMS:
            if o is item or not o["obstacle"] or o.get("sz", 0.0) < cls.VIEW_OCCLUDER_MIN_H_M: continue
            ox1, oy1, ox2, oy2 = o["x"] - o["sx"] / 2, o["y"] - o["sy"] / 2, o["x"] + o["sx"] / 2, o["y"] + o["sy"] / 2
            if ox1 <= item["x"] <= ox2 and oy1 <= item["y"] <= oy2: continue         # the item stands on it
            t0, t1 = 0.0, 1.0                                                          # segment against box (slab test)
            for p, d, q1, q2 in ((x, dx, ox1, ox2), (y, dy, oy1, oy2)):
                if abs(d) < 1e-12:
                    if not (q1 <= p <= q2): t0, t1 = 1.0, 0.0
                    continue
                a, b = (q1 - p) / d, (q2 - p) / d
                t0, t1 = max(t0, min(a, b)), min(t1, max(a, b))
            if t0 < t1: return True
        return False

    def _object_view_spot(self, name, start=None):
        """Where to stand to see the nearest item with that name whole (live 8 Dec: from the spot go_to_object uses, 0.3-0.5 m
        from the item, the top camera saw only upholstery or one face, and YOLO recognised 2 of 8 items). Points around the
        item at the distance view_distance() asks for along each direction (its projected width), in the same room, with no
        wall or tall furniture in between; ranked by how far short of that distance they are, then by how squarely they face
        the item's broad side (a television seen edge-on shows nothing), then by the walk; the first with a planned path wins.
        -> (spot, item, view) or None; view records the wanted and chosen distances."""
        p = self._pose(); start = start or (p["x"], p["y"])
        obstacles = self._boxes()
        for it in sorted((i for i in house.ITEMS if i["label"] == name), key=lambda i: math.hypot(i["x"] - start[0], i["y"] - start[1])):
            cx, cy, sx, sy = it["x"], it["y"], it["sx"], it["sy"]       # the item's own box: footprint() would merge
            room = house.room_of(it["x"], it["y"])                          # touching furniture (sofa + armchair)
            candidates = []
            for k in range(36):
                phi = 2 * math.pi * k / 36
                ux, uy = math.cos(phi), math.sin(phi)                       # direction from the item to the robot
                width = abs(sx * uy) + abs(sy * ux)                         # extent across the line of sight
                half_depth = (abs(sx * ux) + abs(sy * uy)) / 2              # centre to near face along it
                want = self.view_distance(width, it.get("sz", 1.0))
                d = want
                while d >= self.VIEW_MIN_FROM_FACE_M - 1e-9:
                    gx, gy = cx + ux * (half_depth + d), cy + uy * (half_depth + d)
                    inside = any(abs(gx - o["x"]) < o["sx"] / 2 + self.CLEAR_TIGHT and abs(gy - o["y"]) < o["sy"] / 2 + self.CLEAR_TIGHT
                                 for o in obstacles)
                    if (not inside and house.room_of(gx, gy) == room and not house.blocks_view(gx, gy, it["x"], it["y"])
                            and not self._view_occluded(gx, gy, it)):
                        broadside = round(1.0 - min(1.0, width / max(sx, sy)), 1)   # 0: the broad side faces the camera
                        candidates.append((round(want - d, 2), broadside, math.hypot(gx - start[0], gy - start[1]), (gx, gy), want, d))
                    d -= 0.15
            for shortfall, _broad, _dist, goal, want, d in sorted(candidates, key=lambda c: c[:3])[:40]:    # bounded planning work
                for clearance in (self.CLEAR, self.CLEAR_TIGHT):
                    if house.plan_path(start, goal, obstacles, clearance) is not None:
                        return goal, it, {"wanted_from_face_m": round(want, 2), "chosen_from_face_m": round(d, 2),
                                          "shortfall_m": shortfall}
        return None

    def _at_table_front(self, number, tolerance=0.35):
        spot, yaw = self._table_front(number); p = self._pose()
        return math.dist(spot, (p["x"], p["y"])) <= tolerance and abs(_wrap(yaw - p["yaw_deg"])) <= 20

    def _t_visit_tables(self, route):
        """Walk to the front of each table in `route`, in order (repeats allowed: 1 -> 3 -> 1 -> 4 -> 1 -> 2 -> 1). Each leg
        is a fresh guarded walk from where the robot really is; a leg to the table it already faces is skipped. Stops at
        the first leg that fails and reports which legs were completed."""
        legs, previous = [], None
        for index, number in enumerate(route):
            if self.stopped:
                return {"status": "cancelled", "message": f"route cancelled before leg {index + 1}", "data": {"legs": legs}}
            label = f"{previous}->{number}" if previous is not None else f"start->{number}"
            if self._at_table_front(number):
                legs.append({"leg": label, "status": "ok", "motions": 0, "note": "already at this table"})
                previous = number; continue
            result = self._walk_to_table_front(number)
            legs.append({"leg": label, "status": result["status"], "motions": len(result.get("trail", []))})
            if result["status"] != "ok":
                return {"status": result["status"], "message": f"route stopped on leg {index + 1} ({label}): {result['message']}",
                        "data": {"legs": legs, "completed": index, "route": list(route), "pose": self._pose()}}
            previous = number
        path = " -> ".join(str(n) for n in route)
        return {"status": "ok", "message": f"visited tables {path}",
                "data": {"legs": legs, "completed": len(route), "route": list(route),
                         "motions": sum(leg["motions"] for leg in legs), "pose": self._pose()}}

    def _t_go_to_table(self, table, from_table=None):
        """Walk (never teleport) to the open floor in front of table N and face it squarely; with from_table, first be at
        that table."""
        if from_table is not None and from_table != table:
            if math.dist(self._table_front(from_table)[0], (self._pose()["x"], self._pose()["y"])) > 0.35:
                first = self._walk_to_table_front(from_table)
                if first["status"] != "ok":
                    first["message"] = f"could not get to table {from_table} first: {first['message']}"
                    return first
        result = self._walk_to_table_front(table)
        if result["status"] == "ok":
            origin = f"from table {from_table} " if from_table is not None and from_table != table else ""
            result["message"] = f"walked {origin}to the front of table {table} and faced it"
        return result

    @staticmethod
    def _table_front(number):
        from .table_manipulation import front_stand
        item = next(it for it in house.ITEMS if it["label"] == f"table {number}")
        return front_stand(item)

    def _walk_to_table_front(self, number):
        spot, yaw = self._table_front(number)
        label = f"table {number}"
        r = self._walk_path(spot, label)
        if r["status"] != "ok":
            return r
        facing = self._face_heading(yaw, label)
        if facing["status"] != "ok":
            return {**facing, "trail": r.get("trail", [])}
        return {"status": "ok", "message": f"in front of {label}", "data": self._pose(), "trail": r.get("trail", []),
                "goal": (spot[0], spot[1], 0.35)}

    HEAD_LOOK_MAX_DEG = 60.0                    # head turns used to look for a box (HeadYaw range is +-119 deg)

    def _aim_head_at_box(self, colour, table, expect_xy, pose):
        """When the requested table's box is outside the camera's view but within a head turn, turn the head toward it
        (live sweep 2026-12-04: after go_to_table 1 the red box was 36.5 deg to the left, outside the 61 deg view, and
        the tool reported it missing). Only the head moves; the caller turns it back. Returns the head yaw in degrees."""
        if table is None or self.sim != "webots" or not hasattr(self.nao, "move_joints"):
            return 0.0
        target = expect_xy or next(((b["x"], b["y"]) for b in house.CHOCOLATE_BOXES
                                    if b["colour"] == colour and b["table"] == table), None)
        if target is None or math.hypot(target[0] - pose["x"], target[1] - pose["y"]) > VIEW_RANGE:
            return 0.0
        bearing = _wrap(math.degrees(math.atan2(target[1] - pose["y"], target[0] - pose["x"])) - pose["yaw_deg"])
        if abs(bearing) <= FOV_DEG / 2 - 8 or abs(bearing) > self.HEAD_LOOK_MAX_DEG + FOV_DEG / 2 - 8:
            return 0.0
        head = max(-self.HEAD_LOOK_MAX_DEG, min(self.HEAD_LOOK_MAX_DEG, bearing))
        if not self._turn_head(head, 0.0, lambda: self.stopped):
            self._turn_head(0.0, head, lambda: False)
            return 0.0
        self._log({"event": "head_look", "colour": colour, "table": table, "head_yaw_deg": round(head, 1)})
        return head

    def _turn_head(self, to_deg, from_deg, stopped):
        """HeadYaw from from_deg to to_deg in steps the joint-trajectory limit accepts (0.35 rad per call)."""
        steps = max(1, math.ceil(abs(to_deg - from_deg) / 17.0))
        for k in range(1, steps + 1):
            yaw = math.radians(from_deg + (to_deg - from_deg) * k / steps)
            if self.nao.move_joints({"HeadYaw": yaw}, 0.35, stopped).get("status") != "ok":
                return False
        return True

    BOX_PROJECTION_CAMERAS = ("CameraTop", "CameraBottom")

    def _confirm_box_by_projection(self, colour, table, expect_xy):
        """Confirm the box at its measured position with the top camera, then the lower (bottom) one: the box centre is
        projected into each image with that camera's real pose; a colour blob counts if its centre lies within
        max(12 px, 1.5 box widths) of that pixel and it is at most 2.2 box widths + 4 px wide at the camera's distance.
        -> the choose_box_colour success result, or None (with self._projection_checks for the failure evidence)."""
        if not hasattr(self.nao, "camera_view"): return None
        from .camera_detection import CameraDetector
        from .vision_nav import project_point
        if not hasattr(self, "_camera_detector"): self._camera_detector = CameraDetector()
        box = next((b for b in house.CHOCOLATE_BOXES if b["colour"] == colour and b["table"] == table), None)
        if box is None: return None
        point = (expect_xy[0], expect_xy[1], expect_xy[2] if len(expect_xy) > 2 else house.CHOCOLATE_BOX_CENTER_Z)
        checks = []
        for name in self.BOX_PROJECTION_CAMERAS:
            try:
                view = self.nao.camera_view(name)
            except TypeError:                              # a backend whose camera_view has only the top camera
                view = self.nao.camera_view() if name == "CameraTop" else None
            if view is None: continue
            png, width, height, fov, cam_pos, cam_R = view
            uv = project_point(cam_pos, cam_R, point, width, height, fov)
            check = {"camera": name, "projected_px": None if uv is None else [round(uv[0], 1), round(uv[1], 1)]}
            checks.append(check)
            if uv is None or not (0 <= uv[0] < width and 0 <= uv[1] < height):
                check["result"] = "box outside this camera's image"; continue
            f = (width / 2.0) / math.tan(fov / 2.0)
            box_px = max(house.CHOCOLATE_BOX_SIZE) * f / max(math.dist(cam_pos, point), 0.1)
            tol = max(12.0, 1.5 * box_px)
            blobs = self._camera_detector.detect_box_colours(png, (colour,))["detections"]
            best = None
            for d in blobs:
                x0, y0, x1, y1 = d["bbox_xyxy"]
                off = math.hypot((x0 + x1) / 2 - uv[0], (y0 + y1) / 2 - uv[1])
                if off <= tol and x1 - x0 <= 2.2 * box_px + 4 and (best is None or off < best[0]):
                    best = (off, d)
            check.update(blobs=len(blobs), box_px=round(box_px, 1), tolerance_px=round(tol, 1),
                         result="confirmed" if best else "no blob of the box's size at the projected pixel")
            if self.sim == "webots":
                from orbit_ros import auto_evidence
                auto_evidence.annotate_detection(png, {"method": "colour segmentation", "image_width": width,
                                                       "image_height": height, "detections": blobs,
                                                       "context": {"tool": "choose_box_colour", "check": check,
                                                                   "colour": colour, "table": table, "expect": list(point)}},
                                                 tag=f"boxcolour_{'top' if name == 'CameraTop' else 'bottom'}_projection")
            if best:
                off, d = best
                selected = {**box, "perception": "image", "bbox_xyxy": d["bbox_xyxy"], "camera": name,
                            "pixel_offset": round(off, 1), "pixel_area": d["pixel_area"]}
                self.selected_box = selected
                return {"status": "ok", "message": f"visually selected the {colour} chocolate box on table {table} "
                                                   f"({box['room'].replace('_', ' ')}) with the "
                                                   f"{'top' if name == 'CameraTop' else 'bottom'} camera",
                        "data": {"selected": dict(selected), "distance_m": round(math.dist(cam_pos, point), 2),
                                 "perception": "image", "method": "colour segmentation, projected box position",
                                 "checks": checks}}
        self._projection_checks = checks
        return None

    def _t_choose_box_colour(self, colour, table=None, expect_xy=None):
        """Select a visible chocolate box by camera colour and associate it with the nearest visible mapped table."""
        self.selected_box = None; self._projection_checks = None
        p = self._pose()
        head_deg = self._aim_head_at_box(colour, table, expect_xy, p)
        try:
            png = self.nao.camera_png()
        finally:
            if head_deg:
                self._turn_head(0.0, head_deg, lambda: False)
        if png is None:
            return {"status": "failed", "message": "no camera image is available; colour selection requires the Webots top camera"}
        view_yaw = p["yaw_deg"] + head_deg                        # direction the camera looked in
        from .camera_detection import CameraDetector
        if not hasattr(self, "_camera_detector"):
            self._camera_detector = CameraDetector()
        try:
            image = self._camera_detector.detect_box_colours(png, (colour,))
        except (RuntimeError, ValueError) as exc:
            return {"status": "error", "message": f"box-colour detection failed: {exc}"}

        visible_tables = []
        for number, room, tx, ty in house.TABLES:
            distance = math.hypot(tx - p["x"], ty - p["y"])
            bearing = _wrap(math.degrees(math.atan2(ty - p["y"], tx - p["x"])) - view_yaw)
            # With the box's measured position, what must be in view is the box (live: in front of an end slot the
            # table's centre was outside the 61-degree view while the box was in it).
            vx, vy = (expect_xy[0], expect_xy[1]) if expect_xy is not None and number == table else (tx, ty)
            view_bearing = _wrap(math.degrees(math.atan2(vy - p["y"], vx - p["x"])) - view_yaw)
            if (distance <= VIEW_RANGE and abs(view_bearing) <= FOV_DEG / 2
                    and not house.blocks_view(p["x"], p["y"], vx, vy)):
                visible_tables.append({"number": number, "room": room, "x": tx, "y": ty,
                                       "distance": distance, "bearing": bearing})
        if table is not None and not any(item["number"] == table for item in visible_tables):
            return {"status": "failed", "message": f"table {table} is not in the camera view; face it and try again"}

        matches, considered = [], []
        image_width = image["image_width"]
        focal_px = image_width / (2 * math.tan(math.radians(FOV_DEG / 2)))
        for detection in image["detections"]:
            x1, _, x2, _ = detection["bbox_xyxy"]
            image_bearing = (0.5 - ((x1 + x2) / 2) / image_width) * FOV_DEG
            for visible in visible_tables:
                if table is not None and visible["number"] != table:
                    continue
                # a chocolate box is at most ~2x its nominal width in pixels at this table's distance (wood, rugs and
                # furniture of similar hue are much larger)
                # With the box's measured position (a transfer knows it), compare with the box itself: from a stance in
                # front of a table end slot the table centre is far off to the side and the box is nearer than it.
                if expect_xy is not None:
                    ref_d = math.hypot(expect_xy[0] - p["x"], expect_xy[1] - p["y"])
                    ref_b = _wrap(math.degrees(math.atan2(expect_xy[1] - p["y"], expect_xy[0] - p["x"])) - view_yaw)
                    box_px, limit = max(house.CHOCOLATE_BOX_SIZE) * focal_px / max(ref_d, 0.15), 8
                else:
                    ref_b, limit = visible["bearing"], 20
                    box_px = max(house.CHOCOLATE_BOX_SIZE) * focal_px / max(visible["distance"] - 0.3, 0.3)
                bearing_error = abs(_wrap(ref_b - image_bearing))
                considered.append({"bbox_xyxy": detection["bbox_xyxy"], "table": visible["number"],
                                   "image_bearing_deg": round(image_bearing, 1), "reference_bearing_deg": round(ref_b, 1),
                                   "bearing_limit_deg": limit, "width_px": x2 - x1, "max_width_px": round(2.2 * box_px + 4, 1),
                                   "rejected": "too wide" if x2 - x1 > 2.2 * box_px + 4
                                               else ("bearing" if bearing_error > limit else None)})
                if x2 - x1 > 2.2 * box_px + 4:
                    continue
                if bearing_error <= limit:
                    matches.append((visible["distance"], bearing_error, detection, visible, image_bearing))
        if not matches and expect_xy is not None and table is not None:
            # live 8 Dec (return_rerun_20261208): right after placing the box on table 3 the top-camera check failed at
            # 0.46 m although the box stood on the table. The bearing test above ignores where the camera really is and
            # only the top camera was asked. Check again with both head cameras, projecting the measured box with each
            # camera's real pose: a blob of the box's size must sit where the box appears.
            confirmed = self._confirm_box_by_projection(colour, table, expect_xy)
            if confirmed is not None:
                return confirmed
        if not matches:
            if self.sim == "webots":              # evidence: the frame and why each blob was rejected (never raises)
                from orbit_ros import auto_evidence
                auto_evidence.annotate_detection(png, {**image, "context": {
                    "tool": "choose_box_colour", "colour": colour, "table": table, "expect_xy": expect_xy,
                    "pose": p, "view_yaw_deg": round(view_yaw, 1), "head_yaw_deg": head_deg, "considered": considered,
                    "projection_checks": self._projection_checks}},
                    tag="boxcolour_failed")
            return {"status": "failed", "message": f"no visible {colour} chocolate box was detected"
                    + (f" on table {table}" if table is not None else "; face a table and try again"),
                    "data": {"colour_blobs": len(image["detections"]), "considered": considered,
                             "projection_checks": self._projection_checks}}

        distance, _, detection, visible, image_bearing = min(matches, key=lambda item: (item[0], item[1]))
        box = next(item for item in house.CHOCOLATE_BOXES
                   if item["colour"] == colour and item["table"] == visible["number"])
        selected = {**box, "perception": "image", "bbox_xyxy": detection["bbox_xyxy"],
                    "image_bearing_deg": round(image_bearing, 1),
                    "pixel_area": detection["pixel_area"]}
        self.selected_box = selected
        return {"status": "ok", "message": f"visually selected the {colour} chocolate box on table {box['table']} ({box['room'].replace('_', ' ')})",
                "data": {"selected": dict(selected), "distance_m": round(distance, 2), "perception": "image",
                         "method": image["method"], "also_on_tables": sorted(
                             item["table"] for item in house.CHOCOLATE_BOXES
                             if item["colour"] == colour and item["table"] != box["table"])}}

    def _t_go_to_object(self, name, distance="near"):
        """Walk next to the nearest item with that name (see _object_spot) and face it. distance="view" stops instead where
        the top camera can see the whole item (see _object_view_spot), for detect_objects."""
        if distance == "view":
            found = self._object_view_spot(name)
            if found is None: return {"status": "rejected", "message": f"no reachable free place to view a {name} from"}
            spot, item, view = found
            r = self._reach_object(spot, item, name)
            if r["status"] == "ok":
                q = r["data"] or self._pose()
                cx, cy = item["x"], item["y"]
                r["message"] = r.get("message", "") + f"; viewing distance {math.hypot(cx - q['x'], cy - q['y']):.2f} m"
                r["data"] = {**q, "view": {**view, "distance_to_centre_m": round(math.hypot(cx - q["x"], cy - q["y"]), 3)}}
            return r
        found = self._object_spot(name)
        if found is None: return {"status": "rejected", "message": f"no reachable free place next to a {name}"}
        return self._reach_object(*found, name)

    def _reach_object(self, spot, item, name, deadline=None):
        r = self._walk_path(spot, f"the {name}", deadline=deadline)
        if r["status"] == "ok":                                      # face the item at the end
            q = self._pose(); b = _wrap(math.degrees(math.atan2(item["y"] - q["y"], item["x"] - q["x"])) - q["yaw_deg"])
            for m in self.turn_motions(b):
                if deadline is not None and time.monotonic() >= deadline:
                    r.update(status="failed", message="time budget expired while facing the target")
                    break
                t = self._motion(m); r["trail"].append(m)
                if t["status"] != "ok": break
            if r["status"] == "ok" and deadline is not None and time.monotonic() >= deadline:
                r.update(status="failed", message="time budget expired while facing the target")
            r["data"] = self._pose()
        return r

    def _finish(self, call, res):
        res.setdefault("data", None)
        self.calls[res["status"]] = self.calls.get(res["status"], 0) + 1
        t0 = getattr(self, "_call_t0", None)
        self._log({"event": "call", "call": call, **{k: v for k, v in res.items() if not k.startswith("_")},
                   **({"wall_s": round(time.monotonic() - t0, 2)} if t0 is not None else {})})
        if getattr(self, "sim", None) == "webots": self._live_session_status(force=True)
        self._log_coverage(call)
        self._remember(call, res)
        self._trace(call, res)
        return res

    COVERAGE_TOOLS = ("clean", "clean_room", "clean_house", "clean_corners", "clean_direction", "verify_cleaning")

    def _log_coverage(self, call):
        """Evidence: after a cleaning tool, write the coverage grid the job is verified against (covered cells; the free
        cells with their room once per session) so coverage maps are drawn from the real verification data."""
        if call.get("tool") not in self.COVERAGE_TOOLS or not self.covered: return
        try:
            event = {"event": "coverage", "cell_m": CELL, "covered": sorted([i, j] for i, j in self.covered)}
            if not getattr(self, "_coverage_free_logged", False):
                event["free"] = sorted([i, j, r] for (i, j), r in self._free_cells().items())
                self._coverage_free_logged = True
            self._log(event)
        except Exception as exc:                        # evidence must never break a task
            self._log({"event": "coverage_log_error", "error": f"{type(exc).__name__}: {exc}"[:200]})

    # ---------------------------------------------------------------------------------------------------------- memory (advice only)
    def _mem(self, kind, **kw):
        """Write to the memory. A memory error never touches the robot: it is swallowed."""
        if self.memory is None: return
        try: self.memory.add(kind, sim=self.nao.name if self._backend is not None else self.sim, **kw)
        except Exception: pass

    def _remember(self, call, res):
        if self.memory is None: return
        tool = call.get("tool"); spec = HUMANOID_TOOLS.get(tool)
        if spec is None or tool == "recall_memory": return
        try:
            p = self._pose()
        except (RuntimeError, OSError, ConnectionError) as e:
            self._log({"event": "memory_skip", "tool": tool, "reason": f"pose unavailable: {e}"})
            return
        if tool == "describe_view" and res.get("status") == "ok":
            for it in res.get("data") or []:
                self._mem("observation", label=it["label"], room=it.get("room"), x=it["x"], y=it["y"], note=f"seen from ({p['x']}, {p['y']})")
        elif spec.category in ("motion", "macro", "effector", "safety") and tool not in ("pause_cleaning", "resume_cleaning"):
            self._mem("action", tool=tool, args=call.get("args") or None, status=res["status"], room=p["room"], x=p["x"], y=p["y"], yaw=p["yaw_deg"],
                      note=None if res["status"] == "ok" else str(res.get("message", ""))[:160])
            if spec.category == "macro" and res["status"] == "ok": self._mem("position", room=p["room"], x=p["x"], y=p["y"], yaw=p["yaw_deg"], note=f"after {tool}")

    def recall_memory(self, limit=5) -> dict:
        """What the robot remembers that is relevant to where it is now (see orbit_ros/nao/nao_memory.py). Advice only."""
        self._ensure()
        if self.memory is None: return {"enabled": False, "note": "memory is off (--no-memory)"}
        p = self._pose()
        rec = self.memory.recall(sim=self.nao.name, room=p["room"], x=p["x"], y=p["y"], limit=limit)
        return {"enabled": True, **rec, "brief": self.memory.brief(rec), "pose_now": p}

    def task_memory(self, instruction=None, goal=None, limit=3) -> dict:
        """Episodic + semantic recall for a NEW task (past task outcomes and verified strategies), as EVIDENCE for planning.
        Current sensors and the safety guard always override it. Empty when memory is off or retrieval is disabled."""
        self._ensure()
        if self.memory is None: return {"enabled": False, "note": "memory is off (--no-memory)"}
        p = self._pose()
        goal = goal or self._goal_key(instruction)
        tb = self.memory.task_brief(instruction=instruction, goal=goal, sim=self.nao.name, start_room=p["room"], limit=limit)
        return {"enabled": True, "pose_now": p, **tb}

    def _goal_key(self, instruction):
        """Normalize an instruction to a goal key using the house vocabulary (keeps nao_memory a leaf module)."""
        from .nao_memory import NaoMemory
        return NaoMemory.normalize_goal(instruction, rooms=list(house.ROOMS),
                                        objects={it["label"] for it in house.ITEMS})

    def record_episode(self, instruction, result, goal=None, experiment=None, scenario=None, start=None,
                       planned=None, feedback=None, provenance=None) -> dict:
        """Write one TASK episode after a verified outcome (episodic memory) and distil a semantic strategy. Honors write_after_task.
        `result` is the dict returned by robot_call for the task's top-level tool; success/outcome are taken from it + the true pose."""
        if self.memory is None: return {"enabled": False}
        if not getattr(self.memory, "write_after_task", True): return {"enabled": True, "written": False, "reason": "write_after_task disabled"}
        p = self._pose()
        status = (result or {}).get("status")
        success = status == "ok" and not p["fallen"]
        if success and getattr(self, "last_task", None):
            success = bool(self._verify(self.last_task)["passed"])
        g = goal or self._goal_key(instruction)
        tool = (result or {}).get("_tool") or (self.last_task or {}).get("tool")
        args = (self.last_task or {}).get("args")
        executed = [{"tool": tool, "status": status}] if tool else None
        eid = self.memory.add_episode(instruction, goal=g, sim=self.nao.name, experiment=experiment, scenario=scenario,
                                      start=start or {"room": p["room"], "x": p["x"], "y": p["y"], "yaw": p["yaw_deg"]},
                                      planned=planned, executed=executed, outcome=str((result or {}).get("message", ""))[:200],
                                      success=success, final={"room": p["room"], "x": p["x"], "y": p["y"], "yaw": p["yaw_deg"]},
                                      replans=self.replans, failed_actions=self.calls.get("failed", 0), feedback=feedback, provenance=provenance)
        if tool:                                                     # distil a strategy only from a real top-level tool outcome
            self.memory.learn_strategy(g, tool=tool, args=args, success=bool(success), sim=self.nao.name,
                                       note=feedback, provenance=provenance)
        return {"enabled": True, "written": True, "episode_id": eid, "goal": g, "success": bool(success)}

    # ---------------------------------------------------------------------------------------------------------- session tools
    def set_no_go_zone(self, x, y, radius=0.5) -> dict:
        self._ensure()
        for v in (x, y, radius):
            if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v): raise ValueError("x, y and radius must be numbers (metres)")
        if not 0.1 <= radius <= 3: raise ValueError("radius must be 0.1..3 m")
        if not (0 <= x <= self.room[0] and 0 <= y <= self.room[1]):
            raise ValueError(f"no-go zone centre must be inside the {self.room[0]:g} x {self.room[1]:g} m house")
        self.zones.append({"x": float(x), "y": float(y), "r": float(radius)})
        self._log({"event": "set_no_go_zone", "zone": self.zones[-1]}); return {"no_go_zones": list(self.zones)}

    def status(self) -> dict:
        self._ensure()
        return {"robot": self.robot_name, "scene": self.scene, "simulator": self.nao.name, "house_m": list(self.room), "pose": self._pose(),
                "stopped": self.stopped, "bumped_obstacles": list(self.bumps), "no_go_zones": list(self.zones), "calls": dict(self.calls),
                "last_veto": self.last_veto, "cleaning": self.clean_status(), "audit_log": self.log_path}

    def house_info(self) -> dict:
        return {"house_m": list(self.room), "rooms": {k: {"area": list(v[1]), "entry_point": list(v[0][:2])} for k, v in house.ROOMS.items()},
                "room_aliases": {"dining room": "kitchen", "dining area": "kitchen"},
                "items": [{"label": it["label"], "x": it["x"], "y": it["y"], "size": [it["sx"], it["sy"], it["sz"]], "room": house.room_of(it["x"], it["y"])}
                          for it in house.ITEMS]}

    def connection_status(self) -> dict:
        """Transport / simulator health, read-only (never moves the robot, never raises).

        Reports how the MCP server is connected to the robot: which backend is live, whether the live Webots extern
        controller is actually connected (a real sup.getSelf(), not just a listening socket), the single controller
        endpoint used (orbit_ros.ports: WEBOTS_CONTROLLER_URL, the runtime record or the default port 21235), the robot's upright/stopped readiness and the remaining call
        budget. This is the diagnostic to call first when a command 'succeeds' but nothing seems to move.
        """
        from . import humanoid as _h
        info = {"robot": self.robot_name, "simulator": self.sim, "scene": self.scene,
                "transport": "in-process (direct)",
                "connection_state": self.connection_state,
                "recovery_required": self.restart_required,
                "recovery_mode": self._recovery_locked,
                "recovery_action": ("restart the MCP server; then call load_scene before motion"
                                    if self.restart_required else
                                    "call load_scene to unlock motion" if self._recovery_locked else None),
                "call_budget": {"used": self.calls["total"], "max": self.max_calls,
                                "remaining": max(0, self.max_calls - self.calls["total"])}}
        if self.sim == "webots":
            _host, _port, _url = _h.controller_endpoint()       # orbit_ros.ports.endpoint() (default port 21235)
            info["controller_url"] = _url
            info["controller_port"] = _port
            # Do not probe a stale Supervisor after Webots has been replaced. The
            # controller API can block while its old socket is being torn down.
            self._refresh_webots_owner()
            info.update(connection_state=self.connection_state, recovery_required=self.restart_required,
                        recovery_mode=self._recovery_locked,
                        recovery_action=("restart the MCP server; then call load_scene before motion"
                                         if self.restart_required else
                                         "call load_scene to unlock motion" if self._recovery_locked else None))
        backend = self._backend                                   # do NOT touch self.nao: that would force a connection attempt
        if backend is None:
            detail = self._restart_message() if self.restart_required else (
                "recovery mode: the first robot call attaches at the current pose; motion stays locked until load_scene"
                if self._recovery_locked else
                "no backend yet; the first robot call (or load_scene) connects to the simulator")
            info.update(connected=False, backend=None, detail=detail)
            return info
        info["backend"] = backend.name
        try:
            if self.sim == "webots":
                # A real connection answers getSelf(); a merely-listening port would not.
                ok = getattr(backend, "sup", None) is not None and backend.sup.getSelf() is not None
                info["connected"] = bool(ok)
                if ok:
                    x, y, yaw, fallen = backend.pose()
                    info.update(pose={"x": round(x, 3), "y": round(y, 3), "yaw_deg": round(yaw, 1)},
                                fallen=bool(fallen), kinematic_fallbacks=getattr(backend, "fallbacks", 0))
            else:
                info["connected"] = True                          # the fake backend is always "connected"
        except Exception as e:                                    # a dead/paused Webots must not raise out of a status read
            info.update(connected=False, detail=f"{type(e).__name__}: {e}")
            if self.sim == "webots":
                self._require_process_restart(e)
                info.update(connection_state=self.connection_state, recovery_required=True,
                            recovery_action="restart the MCP server; then call load_scene before motion")
        info.update(stopped=self.stopped, ready=not self.stopped and not self.restart_required,
                    last_veto=self.last_veto)
        return info

    CAMERA_MODES = ("overview", "follow", "closeup", "target", "human", "demo", "reset", "free")

    def camera(self, mode="overview", zoom=None, target=None, at=None) -> dict:
        """Adaptive display camera (Phase 16). DISPLAY ONLY: this never calls the LLM, never moves the robot, never changes the
        robot pose or physics, and never touches memory. It only writes the Webots Viewpoint node through the EXISTING Supervisor.

        mode: overview | follow | closeup | target | human | demo | reset.
        zoom: 'in' | 'out' | a positive number (dolly the camera closer/further along its view axis). Applied after the mode.
             zoom may be given on its own (mode omitted/'zoom') to only dolly the current framing.
        target: [x, y] required for mode 'target'; ignored otherwise.
        at: [x, y] or [x, y, z]: zoom toward this point and keep it at the same place in the image (as a mouse-wheel zoom at
            the cursor); the view direction is not changed.

        Returns {"status": ok|error, "mode", "zoom", "available", "simulator", "builtin_follow"?, "detail"?}. Never raises.
        Only the live Webots backend has a viewpoint; in --sim fake it returns status ok with available=False and does nothing.
        """
        from .viewpoint import Viewpoint
        info = {"status": "ok", "mode": None, "zoom": None, "simulator": self.sim, "available": False}
        # Build/cache the Viewpoint against the live backend. Do NOT force a connection in fake unless one already exists.
        backend = self._backend
        if backend is None and self.sim == "webots":
            try: backend = self.nao          # connecting is the normal path for a live camera call
            except Exception as e:
                info.update(status="error", detail=f"no backend: {type(e).__name__}: {e}"); return info
        if backend is None:
            info.update(detail="no backend yet (fake session, not connected); camera is a no-op"); return info
        vp = getattr(self, "_vp", None)
        if vp is None or getattr(vp, "nao", None) is not backend:
            try:
                vp = Viewpoint(backend); self._vp = vp
                vp.focus_fn = lambda: getattr(self, "view_focus", None)
            except Exception as e:
                info.update(status="error", detail=f"viewpoint init failed: {type(e).__name__}: {e}"); return info
        mode = (str(mode).strip().lower() if mode is not None else "overview")
        if mode not in self.CAMERA_MODES and mode not in ("", "zoom"):
            info.update(status="error", detail=f"unknown camera mode {mode!r}; choose from {list(self.CAMERA_MODES)} or 'zoom'")
            return info
        info["available"] = bool(vp.available())
        if not vp.available():
            info.update(detail="no Webots Viewpoint node (not a live Webots world); camera is a no-op"); return info

        zoom_only = mode in ("", "zoom")
        try:
            if zoom_only:
                pass
            elif mode == "overview": r = vp.overview()
            elif mode == "reset": r = vp.reset()
            elif mode == "follow": r = vp.follow()
            elif mode == "free": r = vp.free()
            elif mode == "demo": r = vp.demo()
            elif mode == "closeup": r = vp.closeup()
            elif mode == "human": r = vp.human()
            elif mode == "target":
                if not (isinstance(target, (list, tuple)) and len(target) >= 2):
                    info.update(status="error", detail="mode 'target' needs target=[x, y]"); return info
                r = vp.target([float(target[0]), float(target[1])])
            else:
                info.update(status="error", detail=f"unknown camera mode {mode!r}; choose from {list(self.CAMERA_MODES)} or 'zoom'")
                return info
            if not zoom_only:
                vp.free_mode = mode == "free"           # free camera lasts until another mode is chosen (zooms keep it)
                info["mode"] = r.get("mode", mode)
                if r.get("ok") is False:
                    info.update(status="error", detail=r.get("reason", "camera mode failed"), mode_result=r)
                else:
                    info["builtin_follow"] = r.get("builtin")
                    info["mode_result"] = r
            # optional dolly after the mode (or on its own)
            if zoom is not None:
                zr = vp.zoom(zoom, at=at)
                info["zoom"] = zoom
                info["zoom_result"] = zr
                if zr.get("ok") is False:
                    info.update(status="error", detail=zr.get("reason", "zoom failed"))
            if zoom_only and zoom is None:
                info.update(status="error", detail="give a mode or a zoom amount"); return info
            # render the change on the existing controller so a screenshot would capture it (no motion command = no robot movement)
            vp.render(frames=6)
        except Exception as e:                                   # a display problem must never disturb the robot
            info.update(status="error", detail=f"{type(e).__name__}: {e}"); return info
        self._log({"event": "camera", "mode": info.get("mode"), "zoom": info.get("zoom"), "available": info["available"],
                   "status": info["status"]})
        return info

    def search_github(self, query, limit=5, sort="best") -> dict:
        """Search public GitHub repositories over the internet (read-only, standard library urllib only).

        This does not move the robot and never goes through the safety guard: it only fetches text from GitHub's
        public REST search API (https://api.github.com/search/repositories) so the AI client can answer questions
        about code on the web. A network or API error is returned as a {"status": "error", ...} dict and never
        raised, so a failed search can never disturb the robot. Set a GITHUB_TOKEN in the environment to raise the
        unauthenticated rate limit; none is required for public search.
        """
        import urllib.parse, urllib.request, urllib.error
        q = str(query or "").strip()
        if not q: return {"status": "error", "query": query, "message": "query must be a non-empty string of GitHub search terms"}
        if isinstance(limit, bool) or not isinstance(limit, int): return {"status": "error", "query": q, "message": "limit must be an integer 1..20"}
        if not 1 <= limit <= 20: return {"status": "error", "query": q, "message": "limit must be an integer 1..20"}
        sort = str(sort or "best").lower()
        SORTS = {"best": ("", ""), "stars": ("stars", "desc"), "updated": ("updated", "desc"), "forks": ("forks", "desc")}
        if sort not in SORTS: return {"status": "error", "query": q, "message": f"sort must be one of {sorted(SORTS)}"}
        sort_key, order = SORTS[sort]
        params = {"q": q, "per_page": str(limit)}
        if sort_key: params["sort"] = sort_key; params["order"] = order
        url = "https://api.github.com/search/repositories?" + urllib.parse.urlencode(params)
        headers = {"Accept": "application/vnd.github+json", "User-Agent": "orbit-ros-nao",
                   "X-GitHub-Api-Version": "2022-11-28"}
        token = os.environ.get("GITHUB_TOKEN") or os.environ.get("GH_TOKEN")
        if token: headers["Authorization"] = f"Bearer {token}"
        self._log({"event": "search_github", "query": q, "limit": limit, "sort": sort})
        try:
            req = urllib.request.Request(url, headers=headers, method="GET")
            with urllib.request.urlopen(req, timeout=15) as resp:
                raw = resp.read()
            data = json.loads(raw.decode("utf-8"))
        except urllib.error.HTTPError as e:
            detail = ""
            try: detail = json.loads(e.read().decode("utf-8")).get("message", "")
            except Exception: pass
            return {"status": "error", "query": q, "message": f"GitHub returned HTTP {e.code}" + (f": {detail}" if detail else "")}
        except urllib.error.URLError as e:
            return {"status": "error", "query": q, "message": f"could not reach GitHub (no internet?): {e.reason}"}
        except Exception as e:                                        # malformed JSON, timeout, ...
            return {"status": "error", "query": q, "message": f"{type(e).__name__}: {e}"}
        if not isinstance(data, dict): return {"status": "error", "query": q, "message": "unexpected response from GitHub (not a JSON object)"}
        items = data.get("items") or []
        if not isinstance(items, list): items = []
        repos = [{"full_name": it.get("full_name"), "description": it.get("description"), "url": it.get("html_url"),
                  "stars": it.get("stargazers_count"), "forks": it.get("forks_count"), "language": it.get("language"),
                  "updated": it.get("updated_at")} for it in items[:limit]]
        return {"status": "ok", "query": q, "sort": sort, "total_count": data.get("total_count", len(repos)),
                "count": len(repos), "repositories": repos}

    def search_arxiv(self, query, limit=5) -> dict:
        """Search arXiv public Atom export API for research papers. Read-only and never moves the robot."""
        import urllib.parse, urllib.request, urllib.error
        q = str(query or "").strip()
        if not q: return {"status": "error", "message": "query must be a non-empty string"}
        if isinstance(limit, bool) or not isinstance(limit, int) or not 1 <= limit <= 20:
            return {"status": "error", "message": "limit must be an integer 1..20"}
        url = "https://export.arxiv.org/api/query?" + urllib.parse.urlencode({"search_query": f"all:{q}", "start": 0, "max_results": limit})
        self._log({"event": "search_arxiv", "query": q, "limit": limit})
        try:
            req = urllib.request.Request(url, headers={"User-Agent": "orbit-ros-nao/1.0"})
            # arXiv asks for ~3 s between requests and answers 429/503 when busy (live sweep 2026-12-04: HTTP 429).
            # Retry twice, honouring Retry-After (capped at 10 s); timeouts are retried too; other errors are reported at once.
            for attempt in range(3):
                try:
                    with urllib.request.urlopen(req, timeout=20) as resp:
                        xml = resp.read().decode("utf-8", "replace")
                    break
                except urllib.error.HTTPError as http_error:
                    if http_error.code not in (429, 503) or attempt == 2:
                        raise
                    try: wait = float(http_error.headers.get("Retry-After") or 3.0 * (attempt + 1))
                    except (TypeError, ValueError): wait = 3.0 * (attempt + 1)
                    time.sleep(min(10.0, max(1.0, wait)))
                except (TimeoutError, urllib.error.URLError):
                    if attempt == 2:
                        raise
                    time.sleep(3.0 * (attempt + 1))
            import xml.etree.ElementTree as ET
            root = ET.fromstring(xml)
            ns = {"a": "http://www.w3.org/2005/Atom"}
            papers = []
            for entry in root.findall("a:entry", ns)[:limit]:
                paper_id = (entry.findtext("a:id", default="", namespaces=ns).strip())
                papers.append({
                    "title": " ".join((entry.findtext("a:title", default="", namespaces=ns)).split()),
                    "summary": " ".join((entry.findtext("a:summary", default="", namespaces=ns)).split())[:1500],
                    "url": paper_id,
                    "published": entry.findtext("a:published", default="", namespaces=ns),
                    "authors": [" ".join((a.findtext("a:name", default="", namespaces=ns)).split()) for a in entry.findall("a:author", ns)],
                })
            return {"status": "ok", "query": q, "count": len(papers), "papers": papers}
        except Exception as e:
            return {"status": "error", "query": q, "message": f"{type(e).__name__}: {e}"}

    def search_crossref(self, query, limit=5) -> dict:
        """Search Crossref for DOI-indexed papers, conference works and datasets."""
        import urllib.parse, urllib.request
        q = str(query or "").strip()
        if not q: return {"status": "error", "message": "query must be a non-empty string"}
        if isinstance(limit, bool) or not isinstance(limit, int) or not 1 <= limit <= 20:
            return {"status": "error", "message": "limit must be an integer 1..20"}
        url = "https://api.crossref.org/works?" + urllib.parse.urlencode({"query": q, "rows": limit})
        self._log({"event": "search_crossref", "query": q, "limit": limit})
        try:
            req = urllib.request.Request(url, headers={"User-Agent": "ORBIT-ROS/1.0 (mailto:research@example.invalid)"})
            with urllib.request.urlopen(req, timeout=20) as resp:
                data = json.loads(resp.read().decode("utf-8"))
            works = []
            for item in ((data.get("message") or {}).get("items") or [])[:limit]:
                works.append({"title": (item.get("title") or [""])[0], "doi": item.get("DOI"),
                              "url": item.get("URL"), "type": item.get("type"), "published": item.get("published"),
                              "authors": [f"{a.get('given','')} {a.get('family','')}".strip() for a in item.get("author", [])],
                              "publisher": item.get("publisher"), "citation_count": item.get("is-referenced-by-count", 0)})
            return {"status": "ok", "query": q, "count": len(works), "works": works}
        except Exception as e:
            return {"status": "error", "query": q, "message": f"{type(e).__name__}: {e}"}

    def generate_research_report(self, title, sections=None) -> dict:
        """Create a timestamped Markdown and JSON research report from supplied sections."""
        title = str(title or "").strip()
        if not title: return {"status": "error", "message": "title must be a non-empty string"}
        if sections is not None and not isinstance(sections, dict):
            return {"status": "error", "message": "sections must be an object mapping headings to text"}
        sections = sections or {}
        stamp = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime())
        out_dir = os.path.join(ROOT, "results_research", stamp)
        os.makedirs(out_dir, exist_ok=True)
        lines = [f"# {title}", "", f"Generated: {stamp}", ""]
        for name, body in sections.items():
            lines += [f"## {name}", "", str(body), ""]
        report = {"title": title, "generated_at": stamp, "sections": sections}
        md_path = os.path.join(out_dir, "report.md")
        json_path = os.path.join(out_dir, "report.json")
        open(md_path, "w", encoding="utf-8").write("\n".join(lines))
        open(json_path, "w", encoding="utf-8").write(json.dumps(report, indent=2, ensure_ascii=False))
        self._log({"event": "generate_research_report", "title": title, "out_dir": out_dir})
        return {"status": "ok", "title": title, "out_dir": out_dir, "markdown": md_path, "json": json_path}

    def benchmark_compare(self, paths=None) -> dict:
        import glob
        if paths is not None and (not isinstance(paths, list) or not all(isinstance(p, str) and p.strip() for p in paths)):
            return {"status": "rejected", "message": "paths must be a list of non-empty path strings"}
        missing = [p for p in paths or [] if not os.path.exists(p)]
        if missing:
            return {"status": "rejected", "message": "path not found: " + ", ".join(missing)}
        roots = paths if paths is not None else [os.path.join(ROOT, "benchmarks", "results")]
        summaries = []
        for root in roots:
            files = [root] if os.path.isfile(root) else sorted(
                glob.glob(os.path.join(root, "**", "summary.json"), recursive=True)
            )
            for path in files:
                try:
                    with open(path, encoding="utf-8") as stream:
                        summaries.append({"path": path, "summary": json.load(stream)})
                except Exception as e:
                    summaries.append({"path": path, "error": f"{type(e).__name__}: {e}"})
        valid = [r["summary"] for r in summaries if "summary" in r]
        aggregate = {"runs": len(valid), "success_rate": round(sum(r.get("success_rate", 0) for r in valid) / len(valid), 3) if valid else None,
                     "goal_conditioned_success": round(sum(r.get("goal_conditioned_success", 0) for r in valid) / len(valid), 3) if valid else None,
                     "spl": round(sum(r.get("spl", 0) for r in valid) / len(valid), 3) if valid else None,
                     "true_collisions": sum(r.get("true_collisions", 0) for r in valid)}
        return {"status": "ok", "aggregate": aggregate, "runs": summaries}

    def task_certificate(self, title="ORBIT Task Certificate") -> dict:
        stamp = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime())
        verify = self._verify(self.last_task) if getattr(self, "last_task", None) else {"task": None, "passed": False, "checks": []}
        certificate = {"title": title, "generated_at": stamp, "simulator": self.sim, "transport": controller_endpoint()[2],
                       "verification": verify, "pose": self._pose(), "stopped": self.stopped,
                       "motion_accuracy": self.accuracy_report(), "call_budget": dict(self.calls)}
        out_dir = os.path.join(ROOT, "results_research", f"certificate_{stamp}")
        os.makedirs(out_dir, exist_ok=True)
        path = os.path.join(out_dir, "certificate.json")
        open(path, "w", encoding="utf-8").write(json.dumps(certificate, indent=2, ensure_ascii=False, default=str))
        return {"status": "ok", "passed": verify["passed"], "certificate": certificate, "json": path}

    def spatial_evidence(self, label="spatial") -> dict:
        stamp = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime())
        data = {"label": label, "generated_at": stamp, "pose": self._pose(), "visible_items": self.visible_items(),
                "obstacle_scan": self._t_scan_obstacles()["data"], "map": self.believed_map(), "landmarks": dict(self._landmarks)}
        out_dir = os.path.join(ROOT, "results_live", f"{label}_{stamp}")
        os.makedirs(out_dir, exist_ok=True)
        path = os.path.join(out_dir, "spatial.json")
        open(path, "w", encoding="utf-8").write(json.dumps(data, indent=2, ensure_ascii=False, default=str))
        return {"status": "ok", "json": path, "data": data}

    def replay_export(self, label="replay") -> dict:
        stamp = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime())
        safe = "".join(c if c.isalnum() or c in "-_" else "_" for c in str(label).strip())[:60] or "replay"
        out_dir = os.path.join(ROOT, "results_live", f"{safe}_{stamp}")
        os.makedirs(out_dir, exist_ok=True)
        data = {"label": safe, "generated_at": stamp, "last_plan": self.last_plan,
                "last_task": getattr(self, "last_task", None), "tasks": getattr(self, "tasks", []),
                "start_pose": getattr(self, "start_pose", None), "current_pose": self._pose()}
        path = os.path.join(out_dir, "replay.json")
        open(path, "w", encoding="utf-8").write(json.dumps(data, indent=2, ensure_ascii=False, default=str))
        return {"status": "ok", "json": path, "data": data}

    def get_robot_health(self) -> dict:
        connection = self.connection_status()
        status = self.status()
        return {"status": "ok", "health": "ready" if connection.get("connected") and not status["stopped"] and not status["pose"]["fallen"] else "attention",
                "battery": {"available": False, "value": None, "note": "NAO battery telemetry is unavailable in this Webots world"},
                "temperature": {"available": False, "value": None},
                "motors": {"available": True, "accuracy": self.accuracy_report()},
                "network": {"connected": bool(connection.get("connected")), "port": connection.get("controller_port") if connection.get("connected") else None},
                "fall": bool(status["pose"]["fallen"]), "stopped": status["stopped"]}

    def robot_diagnostics(self) -> dict:
        connection = self.connection_status()
        status = self.status()
        return {"status": "ok", "controller": connection, "pose": status["pose"], "stopped": status["stopped"],
                "bumped_obstacles": status["bumped_obstacles"], "no_go_zones": status["no_go_zones"],
                "sonar": self._t_scan_obstacles()["data"], "motion": self.accuracy_report(),
                "cleaning": status["cleaning"], "calls": status["calls"], "last_veto": status["last_veto"]}

    def relocalize_robot(self) -> dict:
        pose = self._pose()
        view = self.visible_items()
        landmarks = {"pose": pose, "visible": view}
        self._landmarks["_relocalize"] = landmarks
        return {"status": "ok", "message": "relocated against live pose and visible landmarks", "data": landmarks}

    def scene_graph(self, include_memory=False) -> dict:
        """Build a deterministic semantic scene graph from the house map and live pose.

        Objects are geometry-derived, not image-recognized. Relations use current room membership,
        visible field-of-view checks and measured object/robot distances.
        """
        from . import house
        pose = self._pose()
        visible = self.visible_items()
        scan = self._t_scan_obstacles()["data"]
        nodes = []
        edges = []
        for item in house.ITEMS:
            room = house.room_of(item["x"], item["y"])
            nodes.append({"type": "object", "label": item["label"], "room": room,
                          "x": item["x"], "y": item["y"],
                          "distance_m": round(math.hypot(item["x"] - pose["x"], item["y"] - pose["y"]), 2),
                          "visible": any(v["label"] == item["label"] for v in visible)})
        for node in nodes:
            edges.append({"from": "robot", "relation": "located_in", "to": node["room"]} if node["room"] == pose["room"] else
                         {"from": "robot", "relation": "outside_room", "to": node["room"]})
            if node["visible"]:
                edges.append({"from": "robot", "relation": "sees", "to": node["label"]})
                edges.append({"from": "robot", "relation": "distance_m", "to": node["label"],
                              "value": node["distance_m"]})
        graph = {
            "status": "ok",
            "schema": "orbit.scene_graph/v1",
            "observed": {
                "source": "live session",
                "pose": pose,
                "room": pose["room"],
                "visible_items": visible,
                "obstacle_scan": scan,
            },
            "inferred": {
                "source": "house geometry and live pose",
                "room_object_relations": [
                    {"object": node["label"], "room": node["room"], "distance_m": node["distance_m"]}
                    for node in nodes
                ],
                "visible_from_map": [
                    {"object": node["label"], "room": node["room"]}
                    for node in nodes if node["visible"]
                ],
            },
            "unknown": {
                "object_classifier": "not implemented",
                "moving_object_tracking": "not implemented",
                "real_camera_semantics": "not implemented",
                "physical_object_depth": "not implemented",
            },
            "nodes": nodes,
            "edges": edges,
            "perception": "verified house geometry and live pose; no image classification",
        }
        if include_memory:
            graph["memory"] = self.recall_memory(limit=10)
        return graph

    def follow_object(self, name, seconds=10) -> dict:
        item = next((it for it in house.ITEMS if it["label"] == name), None)
        if item is None: return {"status": "rejected", "message": f"unknown object: {name}"}
        if isinstance(seconds, bool) or not isinstance(seconds, (int, float)) or not 1 <= seconds <= 60:
            return {"status": "rejected", "message": "seconds must be 1..60"}
        deadline = time.monotonic() + seconds
        found = self._object_spot(name)
        if found is None:
            return {"status": "rejected", "message": f"no reachable free place next to a {name}"}
        spot, item = found
        if time.monotonic() >= deadline:
            res = {"status": "failed", "message": "time budget expired before reaching the target",
                   "data": self._pose(), "trail": []}
        else:
            res = self._reach_object(spot, item, name, deadline=deadline)
        return {"status": res["status"], "message": f"follow target {name}; {res['message']}",
                "data": {"target": name, "seconds": seconds, "result": res, "pose": self._pose()}}

    def wait_for_object(self, name, timeout_seconds=10) -> dict:
        item = next((it for it in house.ITEMS if it["label"] == name), None)
        if item is None: return {"status": "rejected", "message": f"unknown object: {name}"}
        if isinstance(timeout_seconds, bool) or not isinstance(timeout_seconds, (int, float)) or not 1 <= timeout_seconds <= 120:
            return {"status": "rejected", "message": "timeout_seconds must be 1..120"}
        started = time.monotonic()
        deadline = started + timeout_seconds
        while True:
            visible = any(it["label"] == name for it in self.visible_items())
            if visible:
                break
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                break
            time.sleep(min(0.1, remaining))
        return {"status": "ok" if visible else "failed", "message": "target visible" if visible else "target not visible",
                "data": {"name": name, "visible": visible, "timeout_seconds": timeout_seconds,
                         "elapsed_seconds": round(time.monotonic() - started, 3), "pose": self._pose()}}

    def speak_status(self, language="en") -> dict:
        language = str(language or "en").strip().lower()
        status = self.status()
        text = "Robot ready." if not status["stopped"] and not status["pose"]["fallen"] else ("Robot stopped." if status["stopped"] else "Robot has fallen.")
        return {"status": "ok", "spoken": text, "language": language,
                "message": "status prepared for a language-capable speech adapter; Webots has no speaker connected"}

    def cancel_task(self) -> dict:
        self.stopped = True
        self._paused_task = {"task": self.last_task, "plan": self.last_plan}
        return {"status": "ok", "message": "cancellation requested; motion stops at the next safe boundary",
                "data": {"paused_task_saved": self.last_task is not None, "stopped": True}}

    def resume_task(self) -> dict:
        if self._paused_task is None:
            return {"status": "rejected", "message": "no cancellable task is saved"}
        self.stopped = False
        saved = self._paused_task
        self._paused_task = None
        return {"status": "ok", "message": "stop latch cleared; the cancelled task was not replayed",
                "data": {"saved_task": saved}}

    def capture_evidence(self, label="live-evidence", experiment_id=None,
                         llm_provider=None, llm_model=None) -> dict:
        stamp = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime())
        safe = "".join(c if c.isalnum() or c in "-_" else "_" for c in str(label).strip())[:60] or "live-evidence"
        for field, value in (("experiment_id", experiment_id), ("llm_provider", llm_provider),
                             ("llm_model", llm_model)):
            if value is not None and not isinstance(value, str):
                raise ValueError(f"{field} must be a string")
        experiment_id = (experiment_id or "").strip() or uuid.uuid4().hex
        if llm_provider is not None: llm_provider = llm_provider.strip() or None
        if llm_model is not None: llm_model = llm_model.strip() or None
        out_dir = os.path.join(ROOT, "results_live", f"{safe}_{stamp}")
        os.makedirs(out_dir, exist_ok=True)
        evidence = {"label": safe, "generated_at": stamp, "experiment_id": experiment_id,
                    "llm_provider": llm_provider, "llm_model": llm_model,
                    "connection": self.connection_status(),
                    "status": self.status(), "map": self.believed_map(), "accuracy": self.accuracy_report()}
        try:
            from .screenshot import ScreenshotError, capture_session
            evidence["screenshot"] = capture_session(
                self, category="03_Robot_Execution", scenario=safe,
                tool="capture_evidence", execution_status="LIVE VERIFIED",
                result={"evidence_label": safe}, label="snapshot",
                llm_provider=llm_provider, llm_model=llm_model,
                experiment_id=experiment_id)
        except (OSError, RuntimeError, ScreenshotError, ValueError) as exc:
            evidence["screenshot"] = {
                "status": "NOT TESTED",
                "message": f"{type(exc).__name__}: {exc}",
            }
        json_path = os.path.join(out_dir, "evidence.json")
        with open(json_path, "w", encoding="utf-8") as stream:
            json.dump(evidence, stream, indent=2, ensure_ascii=False, default=str)
        return {"status": "ok", "label": safe, "out_dir": out_dir, "json": json_path, "data": evidence}

    def export_session_report(self, title="ORBIT Session Report") -> dict:
        return self.generate_research_report(title, {
            "Connection": self.connection_status(),
            "Status": self.status(),
            "Motion Accuracy": self.accuracy_report(),
            "Cleaning": self.clean_status(),
            "Tasks": getattr(self, "tasks", []),
        })

    def mark_landmark(self, name) -> dict:
        name = str(name or "").strip()
        if not name: return {"status": "rejected", "message": "name must be non-empty"}
        pose = self._pose()
        self._landmarks[name] = {"name": name, "pose": pose, "room": pose["room"], "visible": self.visible_items()}
        return {"status": "ok", "message": f"landmark {name} marked", "data": self._landmarks[name]}

    def safe_patrol(self, rooms=None, rounds=1) -> dict:
        if isinstance(rounds, bool) or not isinstance(rounds, int) or not 1 <= rounds <= 3:
            return {"status": "rejected", "message": "rounds must be 1..3"}
        results = []
        for round_number in range(1, rounds + 1):
            result = self._t_patrol_rooms(rooms=rooms, stop_at_start=True)
            results.append({"round": round_number, "status": result["status"], **(result.get("data") or {})})
            if result["status"] != "ok":
                break
        completed = sum(result["status"] == "ok" for result in results)
        failures = [
            {"round": result["round"], **failure}
            for result in results
            for failure in result.get("failures", [])
        ]
        return {
            "status": "ok" if completed == rounds else "failed",
            "message": f"completed {completed} of {rounds} patrol round(s)",
            "data": {
                "rounds_requested": rounds,
                "rounds_completed": completed,
                "rounds": results,
                "visited": [room for result in results for room in result.get("visited", [])],
                "observations": [observation for result in results for observation in result.get("observations", [])],
                "returned_to_start": all(result.get("returned_to_start", False) for result in results),
                "failures": failures,
                "pose": results[-1].get("pose", self._pose()),
            },
        }

    def human_await(self, timeout_seconds=10) -> dict:
        if isinstance(timeout_seconds, bool) or not isinstance(timeout_seconds, (int, float)) or not 1 <= timeout_seconds <= 120:
            return {"status": "rejected", "message": "timeout_seconds must be 1..120"}
        self.stopped = True
        return {"status": "ok", "message": "awaiting human safely; robot remains stopped",
                "data": {"stopped": self.stopped, "timeout_seconds": timeout_seconds, "pose": self._pose()}}

    def believed_map(self, cell=0.25) -> dict:
        self._ensure()
        w, h = self.room; nx, ny = int(round(w / cell)), int(round(h / cell)); p = self._pose()
        arrow = ">^<v"[int(((p["yaw_deg"] + 45) % 360) // 90)]
        obs = self.known_obstacles(); rows = []
        walls = set()                                                # cells a wall line runs through (walls are thinner than a cell)
        for x1, y1, x2, y2 in house.WALLS:
            n = int(max(abs(x2 - x1), abs(y2 - y1)) / (cell / 2)) + 1
            for k in range(n + 1):
                px, py = x1 + (x2 - x1) * k / n, y1 + (y2 - y1) * k / n
                walls.add((min(nx - 1, int(px / cell)), min(ny - 1, int(py / cell))))
        for j in range(ny - 1, -1, -1):
            line = ""
            for i in range(nx):
                cx, cy = (i + 0.5) * cell, (j + 0.5) * cell
                if (i, j) == (min(nx - 1, int(p["x"] / cell)), min(ny - 1, int(p["y"] / cell))): ch = arrow
                elif (i, j) in walls: ch = "|"
                elif any(not o.get("wall") and abs(cx - o["x"]) <= o["sx"] / 2 and abs(cy - o["y"]) <= o["sy"] / 2 for o in obs): ch = "#"
                elif any(math.hypot(cx - z["x"], cy - z["y"]) <= z["r"] for z in self.zones): ch = "X"
                else: ch = "."
                line += ch
            rows.append(line)
        return {"map": "\n".join(rows), "legend": f"one character = {cell} m; {arrow} robot heading, | wall, # furniture or bump, X no-go zone; top row = north (+y)"}

    # ---------------------------------------------------------------------------------------------------------- visual debugging
    def _obstacle_view(self):
        """Obstacles the robot works with now, split by where they come from: bumps, sonar echoes (they expire), no-go zones."""
        return {"obstacles": {"bumped": [{"x": b["x"], "y": b["y"]} for b in self.bumps],
                              "sonar": [{"x": o["x"], "y": o["y"], "expires_in_motions": max(0, o["expires"] - self.motions)} for o in self.sonar_obs],
                              "no_go_zones": [dict(z) for z in self.zones]}}

    def debug_state(self) -> dict:
        """Current target, planned route, robot position, obstacle locations and task status in one dictionary."""
        self._ensure()
        d = self._dbg; t = d["task"]
        return {"task": t, "target": d["target"], "route": list(d["route"]), "next_waypoint": d["next"], "plan": [dict(s) for s in d["plan"]], "pose": self._pose(),
                **self._obstacle_view(), "replans": self.replans, "motions": self.motions, "collisions": self.collisions, "last_veto": self.last_veto}

    def debug_view(self, cell=0.25) -> dict:
        """The house map with the route (*), the target (T), unmapped obstacles found by bump or sonar (?) and the robot (arrow) drawn in,
        next to the state of debug_state. Reads only the session state: it does not move the robot."""
        st = self.debug_state(); grid = [list(row) for row in self.believed_map(cell)["map"].splitlines()]
        ny, nx = len(grid), len(grid[0])
        def put(x, y, ch, over=(".", "*", "#", "X")):
            i, j = min(nx - 1, max(0, int(x / cell))), min(ny - 1, max(0, int(y / cell)))
            if grid[ny - 1 - j][i] in over: grid[ny - 1 - j][i] = ch
        for (x0, y0), (x1, y1) in zip(st["route"], st["route"][1:]):
            n = max(1, int(math.hypot(x1 - x0, y1 - y0) / (cell / 2)))
            for k in range(n + 1): put(x0 + (x1 - x0) * k / n, y0 + (y1 - y0) * k / n, "*", over=(".",))
        for o in st["obstacles"]["bumped"] + st["obstacles"]["sonar"]: put(o["x"], o["y"], "?", over=(".", "#", "*"))
        if st["target"]: put(st["target"]["x"], st["target"]["y"], "T", over=(".", "*", "#", "X", "?"))
        p, t = st["pose"], st["task"]
        lines = [f"task: {t['tool']} {json.dumps(t['args'])} -> {t['status']}: {t['message']}" if t else "task: none yet",
                 f"target: {st['target']['label']} at ({st['target']['x']}, {st['target']['y']})" if st["target"] else "target: none",
                 f"robot: ({p['x']}, {p['y']}) facing {p['yaw_deg']} deg in the {p['room']}" + (" FALLEN" if p["fallen"] else ""),
                 f"route: {len(st['route'])} waypoints, next {st['next_waypoint']}", f"replans {st['replans']}, bumps/sonar {len(st['obstacles']['bumped'])}/{len(st['obstacles']['sonar'])}"]
        if st["plan"]:
            cur = next((s for s in st["plan"] if s["state"] == "running"), None)
            lines.insert(1, f"plan: {sum(s['state'] == 'done' for s in st['plan'])}/{len(st['plan'])} done" + (f", now: {cur['do']}" if cur else ""))
        return {**st, "map": "\n".join("".join(r) for r in grid), "summary": lines,
                "legend": f"one character = {cell} m; arrow robot, T target, * planned route, ? unmapped obstacle (bump or sonar), # furniture, | wall, X no-go zone; top row = north (+y)"}

    def _trace(self, call, res):
        """After every motion, macro, effector or safety call: one compact record in the audit log and the status label in the Webots view.
        Diagnostic only: a lost connection (pose read fails) must never turn an already-formed result into an exception."""
        spec = HUMANOID_TOOLS.get(call.get("tool"))
        if spec is None or spec.category not in ("motion", "macro", "effector", "safety"): return
        try:
            st = self.debug_state()
            self._log({"event": "debug", "tool": call["tool"], "status": res["status"], "target": st["target"], "route": st["route"], "next_waypoint": st["next_waypoint"],
                       "pose": st["pose"], **self._obstacle_view(), "replans": st["replans"]})
        except (RuntimeError, OSError, ConnectionError) as e:         # the simulator/connection is gone: record it, do not raise
            self._log({"event": "debug", "tool": call["tool"], "status": res["status"], "pose": None, "note": f"debug state unavailable: {e}"})
        self._show()

    def _show(self):
        show = getattr(self.nao, "show", None) if self._backend is not None else None
        if show:
            try: show(self.debug_view()["summary"])
            except Exception: pass                                    # a display problem never touches the robot

    def capabilities(self) -> dict:
        return {"robot": self.robot_name, "simulator": self.sim, "tools": {n: {"args": {k: {"kind": a.kind, "min": a.min, "max": a.max, "values": list(a.values)}
                                                                                    for k, a in s.args.items()}, "preconditions": list(s.pre)}
                                                                       for n, s in HUMANOID_TOOLS.items()},
                "rooms": sorted(house.ROOMS), "safety": "every motion passes the argument check and the humanoid safety guard"}

    def _live_session_status(self, pose=None, force=False):
        """Robot status for the dashboard when no home dock runs in this session (live scripts build the MCP server
        without it; with a dock, HomeDock.publish writes a fuller record). Uses only values the session already holds
        (the pose comes from the event being logged; the robot is not queried). Battery is None: there is no battery
        model without the dock. Never raises."""
        if getattr(self, "dock", None) is not None: return
        try:
            from orbit_ros import live_status
            if pose: self._live_pose = pose
            pose = getattr(self, "_live_pose", None) or {}
            task = (getattr(self, "_dbg", None) or {}).get("task") or {}
            running = task.get("status") == "running"
            last = getattr(self, "last_task", None) or {}
            carry = getattr(self, "_carry_state", None)
            fallen = bool(pose.get("fallen"))
            live_status.write_status({
                "phase": "error" if fallen else ("busy" if running else "idle"), "dock_state": None,
                "dock_note": "home dock off in this session (no battery model)", "battery_pct": None,
                "seconds_to_full": None, "docked": None, "task": task.get("tool") if running else None,
                "task_result": None if running else last.get("status"), "error": None, "fallen": fallen,
                "returning": False, "in_flight": int(running),
                "xy": [round(pose["x"], 3), round(pose["y"], 3)] if "x" in pose and "y" in pose else None,
                "yaw_deg": pose.get("yaw_deg"), "room": pose.get("room"),
                "motions_total": int(getattr(self, "motions", 0) or 0),
                "carrying": None if carry is None else {"colour": carry.get("colour"), "from_table": carry.get("from_table")},
                "stopped": bool(getattr(self, "stopped", False)), "scene": getattr(self, "scene", None),
                "posture": getattr(self, "posture", None), "connection_state": getattr(self, "connection_state", None),
                "port": None, "tool_count": None, "tool_source": None,
                "command": {"tool": task.get("tool"), "args": json.dumps(task.get("args") or {}, default=str)[:200]} if running else None,
                "result": None if running or not last else {"tool": last.get("tool"),
                                                            "args": json.dumps(last.get("args") or {}, default=str)[:200],
                                                            "status": last.get("status"), "message": task.get("message")},
                "source": "session",
            }, force=force)
        except Exception:
            pass

    def _log(self, rec):
        if getattr(self, "sim", None) == "webots":           # live dashboard feed (orbit_ros/live_status.py); never raises
            from orbit_ros import live_status
            live_status.event(rec.get("event", "session"), **{k: v for k, v in rec.items() if k != "event"})
            self._live_session_status(rec.get("pose"))
        if not self.log_path: return
        try:
            with open(self.log_path, "a", encoding="utf-8") as f: f.write(json.dumps({"t": round(time.time(), 3), **rec}, default=str) + "\n")
        except OSError: pass
