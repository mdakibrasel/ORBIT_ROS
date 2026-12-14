"""Live evidence for capabilities that had no current-build screenshots: docked start, the NAO's own camera, colour
detection at a table, an unmapped obstacle on the route, a no-go zone on the route, the stop latch and argument
validation. Everything goes through HumanoidSession.robot_call (the MCP tool path) on the real Webots NAO.

Scene setup (allowed only here, never in product code): one unmapped 0.3 m box is inserted on the planned route for the
obstacle scenario and removed afterwards; load_scene resets the robot between scenarios. The robot is never moved by
the script during a scenario. The torso position is sampled after every simulation step block (wrapped nao.step) to
record the real trajectory; plots draw that trajectory and the route the planner returned, nothing else.

    python tools/live/evidence_capture_live.py
Writes results_experiments/evidence_capture_<stamp>/ (PNG screenshots, camera frames, plots, summary.json).
"""
import base64, json, math, os, sys, time
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT); sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from house_views_live import shoot
from orbit_ros.nao import house

STAMP = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime())
OUT = os.path.join(ROOT, "results_experiments", f"evidence_capture_{STAMP}")
SUMMARY = {"started_utc": STAMP, "scenarios": {}}


def save_json():
    with open(os.path.join(OUT, "summary.json"), "w", encoding="utf-8") as fh:
        json.dump(SUMMARY, fh, indent=1, default=str)


def slim(r):
    """Tool result without bulky fields (images, long trails)."""
    if not isinstance(r, dict): return r
    out = {k: v for k, v in r.items() if not k.startswith("_") and k not in ("trail",)}
    if "trail" in r: out["motions"] = len(r["trail"])
    return out


class Tracker:
    """Samples the robot origin after every nao.step call while active."""
    def __init__(self, s):
        self.s, self.points, self.on = s, [], False
        real = s.nao.step
        def step(*a, **k):
            r = real(*a, **k)
            if self.on:
                x, y, _ = s.nao.node.getPosition(); self.points.append((round(x, 4), round(y, 4)))
            return r
        s.nao.step = step


def camera_frame(s, name):
    png = s.nao.camera_png()
    if png is None: return None
    path = os.path.join(OUT, name)
    with open(path, "wb") as fh: fh.write(png)
    return os.path.basename(path)


def overhead(s, name, cx, cy, z=5.0, fov=1.0):
    return shoot(s, OUT, {name: (cx, cy, z, 0, 89, fov)})


def plot(name, title, points, waypoints, zone=None, box=None):
    import matplotlib; matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle, Circle
    fig, ax = plt.subplots(figsize=(8, 6.6))
    for o in house.obstacles():
        ax.add_patch(Rectangle((o["x"] - o["sx"] / 2, o["y"] - o["sy"] / 2), o["sx"], o["sy"],
                               color="0.25" if o.get("wall") else "0.7", lw=0))
    if zone: ax.add_patch(Circle((zone["x"], zone["y"]), zone["r"], color="tab:red", alpha=0.25, label="no-go zone"))
    if box: ax.add_patch(Rectangle((box[0] - 0.15, box[1] - 0.15), 0.3, 0.3, color="tab:orange", label="unmapped box (not on the map)"))
    if waypoints:
        ax.plot([w[0] for w in waypoints], [w[1] for w in waypoints], "--", color="tab:blue", lw=1.5, label="route returned by the planner")
    if points:
        ax.plot([p[0] for p in points], [p[1] for p in points], color="tab:green", lw=1.8, label="measured robot path (Supervisor)")
        ax.plot(*points[0], "o", color="black", label="start"); ax.plot(*points[-1], "s", color="black", label="end")
    ax.set_xlim(0, 10); ax.set_ylim(0, 8); ax.set_aspect("equal"); ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)")
    ax.set_title(title, fontsize=10); ax.legend(loc="upper right", fontsize=7)
    fig.tight_layout(); fig.savefig(os.path.join(OUT, name), dpi=130); plt.close(fig)
    return name


def walk_scenario(s, tr, key, room, zone=None, box_on_route=False, along=1.3, radius=0.4):
    s.load_scene("living_room")
    start = s._pose()
    goal = house.ROOMS[room][0][:2]
    route0 = house.plan_path((start["x"], start["y"]), goal, s._boxes(), s.CLEAR)
    # a point `along` metres along the planned route
    acc, at = 0.0, None
    for a, b in zip(route0, route0[1:]):
        d = math.hypot(b[0] - a[0], b[1] - a[1])
        if acc + d >= along:
            f = (along - acc) / d; at = (a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1])); break
        acc += d
    info = {"start": start, "goal": goal, "initial_route": route0, "point_on_route": at, "along_m": along}
    box_node = None
    if box_on_route:
        root = s.nao.sup.getRoot().getField("children")
        root.importMFNodeFromString(-1, "DEF EVIDENCE_BOX Solid { translation %.3f %.3f 0.15 children [ Shape { appearance "
                                    "PBRAppearance { baseColor 0.85 0.35 0.1 roughness 1 metalness 0 } geometry Box { size 0.3 0.3 0.3 } } ] "
                                    "boundingObject Box { size 0.3 0.3 0.3 } physics Physics { mass 2 } name \"evidence box\" }" % at)
        box_node = s.nao.sup.getFromDef("EVIDENCE_BOX"); s.nao.step(10)
    if zone:
        zone = {"x": round(at[0], 3), "y": round(at[1], 3), "r": radius}
        info["zone_set"] = s.set_no_go_zone(zone["x"], zone["y"], zone["r"])
    cx, cy = (start["x"] + goal[0]) / 2, (start["y"] + goal[1]) / 2
    info["view_before"] = overhead(s, f"{key}_overhead_before", cx, cy)
    tr.points, tr.on = [], True
    r = s.robot_call("go_to_room", {"room": room})
    tr.on = False
    info["result"] = slim(r); info["final_route"] = r.get("waypoints"); info["samples"] = len(tr.points)
    info["view_after"] = overhead(s, f"{key}_overhead_after", cx, cy)
    if zone:
        info["min_distance_to_zone_centre_m"] = round(min(math.hypot(x - zone["x"], y - zone["y"]) for x, y in tr.points), 3)
        info["zone_radius_m"] = zone["r"]
    if box_node is not None:
        bx, by, _ = box_node.getPosition()
        info["box_final_xy"] = [round(bx, 3), round(by, 3)]
        info["box_moved_m"] = round(math.hypot(bx - at[0], by - at[1]), 3)
        info["min_distance_robot_to_box_centre_m"] = round(min(math.hypot(x - at[0], y - at[1]) for x, y in tr.points), 3)
        info["scan_obstacles_after"] = slim(s.robot_call("scan_obstacles", {}))
    info["plot"] = plot(f"{key}_path.png", f"{key.replace('_', ' ')}: go_to_room({room}) -> {r.get('status')}, "
                        f"{len(r.get('trail') or [])} motions, {r.get('replans', 0)} replans",
                        tr.points, r.get("waypoints"), zone=zone, box=at if box_on_route else None)
    if box_node is not None: box_node.remove(); s.nao.step(5)
    with open(os.path.join(OUT, f"{key}_trajectory.json"), "w") as fh: json.dump(tr.points, fh)
    return info


def main():
    os.makedirs(OUT, exist_ok=True)
    from orbit_ros.nao.humanoid import HumanoidSession
    s = HumanoidSession(sim="webots", log_dir=False)
    tr = Tracker(s)
    sc = SUMMARY["scenarios"]
    if "--detour" in sys.argv:          # obstacle / zone inside the kitchen, past the door, where a way around exists
        sc["unmapped_obstacle_detour"] = walk_scenario(s, tr, "unmapped_obstacle_detour", "kitchen", box_on_route=True, along=2.2)
        save_json(); print("unmapped_obstacle_detour", sc["unmapped_obstacle_detour"]["result"].get("status"), flush=True)
        sc["no_go_zone_detour"] = walk_scenario(s, tr, "no_go_zone_detour", "kitchen", zone=True, along=2.2, radius=0.3)
        save_json(); print("no_go_zone_detour", sc["no_go_zone_detour"]["result"].get("status"), flush=True)
        s.load_scene("living_room")
        sc["dock_start_side_view"] = {"views": shoot(s, OUT, {"dock_start_side": (5.45, 1.6, 1.25, 90, 12, 1.0)})}
        save_json(); print("done ->", OUT, flush=True); return

    # 1. docked start + the robot's own camera
    s.load_scene("living_room")
    sc["dock_start"] = {"pose": s._pose(), "dock_status": slim(s.robot_call("dock_status", {})),
                        "views": shoot(s, OUT, {"dock_start_front": (3.9, 3.45, 1.35, 0, 14, 1.0),
                                                "dock_start_wide": (3.2, 1.6, 1.7, 40, 18, 1.1)}),
                        "nao_top_camera": camera_frame(s, "dock_start_nao_top_camera.png")}
    save_json(); print("dock_start", flush=True)

    # 2. colour detection at table 1
    r = s.robot_call("go_to_table", {"table": 1})
    det = s.robot_call("detect_objects", {})
    sel = s.robot_call("choose_box_colour", {"colour": "red", "table": 1})
    p = s._pose()
    sc["colour_detection"] = {"go_to_table": slim(r), "detect_objects": slim(det), "choose_box_colour": slim(sel),
                              "nao_top_camera": camera_frame(s, "table1_nao_top_camera.png"),
                              "views": shoot(s, OUT, {"table1_robot_at_table": (p["x"] - 1.3 * math.cos(math.radians(p["yaw_deg"] - 35)),
                                                                                p["y"] - 1.3 * math.sin(math.radians(p["yaw_deg"] - 35)),
                                                                                1.1, p["yaw_deg"] - 35, 20, 1.0)})}
    save_json(); print("colour_detection", sel.get("status"), flush=True)

    # 3. unmapped obstacle on the route, 4. no-go zone on the route
    sc["unmapped_obstacle"] = walk_scenario(s, tr, "unmapped_obstacle", "kitchen", box_on_route=True)
    save_json(); print("unmapped_obstacle", sc["unmapped_obstacle"]["result"].get("status"), flush=True)
    sc["no_go_zone"] = walk_scenario(s, tr, "no_go_zone", "kitchen", zone=True)
    save_json(); print("no_go_zone", sc["no_go_zone"]["result"].get("status"), flush=True)

    # 5. stop latch, 6. argument validation
    s.load_scene("living_room")
    before = s._pose()
    stop = s.robot_call("stop_robot", {})
    walk = s.robot_call("walk_forward", {"steps": 1})
    after = s._pose()
    sc["stop_latch"] = {"stop_robot": slim(stop), "walk_forward_after_stop": slim(walk),
                        "moved_m": round(math.hypot(after["x"] - before["x"], after["y"] - before["y"]), 4)}
    s.load_scene("living_room")
    sc["argument_validation"] = {"go_to_room_narnia": slim(s.robot_call("go_to_room", {"room": "narnia"})),
                                 "walk_forward_99": slim(s.robot_call("walk_forward", {"steps": 99})),
                                 "turn_text": slim(s.robot_call("turn", {"degrees": "left"}))}
    save_json(); print("done ->", OUT, flush=True)


if __name__ == "__main__":
    main()
