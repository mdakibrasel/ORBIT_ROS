"""Map-based route preview for a validated MetaTool plan; never commands the robot."""
from __future__ import annotations
import math

from orbit_ros.nao import house


_UNMODELED_MOVEMENT = {
    "walk_forward", "walk_backward", "side_step", "clean", "clean_room", "clean_house",
    "clean_corners", "clean_direction", "run_plan",
}


def _path(session, start, goal):
    boxes = session._boxes()
    return (house.plan_path(start, goal, boxes, session.CLEAR)
            or house.plan_path(start, goal, boxes, session.CLEAR_TIGHT))


def _distance(path):
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(path, path[1:]))


def preview_plan(session, plan):
    """Estimate supported navigation paths against current map/obstacles without moving or recording robot actions."""
    try:
        pose = session._pose()
        order = plan.topo_order()
    except (RuntimeError, ValueError) as exc:
        return {"status": "error", "ready": False, "moved": False, "message": str(exc), "steps": []}

    start = (pose["x"], pose["y"])
    current = start
    reports = []
    blocked = False
    incomplete = False
    total_distance = 0.0
    start_pose = getattr(session, "start_pose", None)

    for step in order:
        args = step.args
        goals = []
        if step.tool == "go_to_room":
            room = args.get("room")
            if room in house.ROOMS:
                goals = [(room, house.ROOMS[room][0][:2])]
        elif step.tool == "go_to":
            x, y = args.get("x"), args.get("y")
            if (isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x)
                    and isinstance(y, (int, float)) and not isinstance(y, bool) and math.isfinite(y)):
                goals = [(f"({x}, {y})", (float(x), float(y)))]
        elif step.tool in ("go_to_object", "join_tv_watching"):
            if step.tool == "join_tv_watching":
                goals = [("beside the sofa", (1.6, 1.65))]
            else:
                name = args.get("name")
                found = session._object_spot(name, start=current) if isinstance(name, str) else None
                if found:
                    goals = [(name, found[0])]
                else:
                    reports.append({"step": step.id, "tool": step.tool, "status": "blocked",
                                    "reason": f"no reachable free place beside {name!r}"})
                    blocked = True
                    continue
        elif step.tool == "go_to_station":
            goals = [("home station", house.HOME_STATION["park"])]
        elif step.tool == "return_to_start":
            if start_pose is not None:
                goals = [("start", start_pose[:2])]
            else:
                reports.append({"step": step.id, "tool": step.tool, "status": "unavailable",
                                "reason": "the session has no recorded start pose"})
                incomplete = True
                continue
        elif step.tool == "tour_house":
            goals = [(room, house.ROOMS[room][0][:2]) for room in house.ROOMS]
            if args.get("finish", "stay") == "start" and start_pose is not None:
                goals.append(("start", start_pose[:2]))
        elif step.tool in _UNMODELED_MOVEMENT:
            reports.append({"step": step.id, "tool": step.tool, "status": "unmodeled",
                            "reason": "this tool's full motion pattern is not represented by the route preview"})
            incomplete = True
            continue
        else:
            reports.append({"step": step.id, "tool": step.tool, "status": "no_route",
                            "reason": "no walking route is required"})
            continue

        segments = []
        for label, goal in goals:
            path = _path(session, current, goal)
            if path is None:
                segments.append({"target": label, "status": "blocked",
                                 "reason": "no map route around walls, furniture, bumped obstacles, and no-go zones"})
                blocked = True
                break
            length = _distance(path)
            segments.append({"target": label, "status": "reachable",
                             "distance_m": round(length, 2),
                             "path": [[round(x, 2), round(y, 2)] for x, y in path]})
            total_distance += length
            current = tuple(goal)
        reports.append({"step": step.id, "tool": step.tool,
                        "status": "reachable" if len(segments) == len(goals) and all(x["status"] == "reachable" for x in segments)
                        else "blocked",
                        "segments": segments})

    status = "blocked" if blocked else ("incomplete" if incomplete else "ready")
    return {
        "status": "ok",
        "preview_status": status,
        "ready": status == "ready",
        "moved": False,
        "start": {"x": pose["x"], "y": pose["y"], "room": pose["room"]},
        "estimated_walk_m": round(total_distance, 2),
        "steps": reports,
        "note": "Map estimate only; live observations and the safety guard recheck every motion during execution.",
    }
