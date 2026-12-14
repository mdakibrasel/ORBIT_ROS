"""Live before/after test of the display camera on the Webots NAO.

  --phase before   the previous camera code, loaded unchanged from git (HEAD:orbit_ros/nao/viewpoint.py): mode 'follow',
                   i.e. Webots' built-in Tracking Shot from a camera placed above the walls
  --phase after    the task-aware tracker (viewpoint.Viewpoint.track_start, started by load_scene)

Both phases run the same real tasks through robot_call (navigation with turns, turning in place, a cleaning stroke, walking
to a table and selecting a box by camera; with --tasks full also a box transfer and its return) and read the REAL Viewpoint
node every 4 simulation steps: position, orientation and field of view. From those samples (not from the tracker's own
intent) it measures how the camera actually looked at the robot:
  - robot_in_view: the robot's feet and head inside the rendered frame (measured 1314x627 view, the node's fieldOfView),
  - pitch: how steeply the view axis points down (floor-only views have a steep pitch),
  - distance from the camera to the robot, and the frame-to-frame camera movement (jumps).
Unedited 3D-view screenshots are saved at the same moments of each task in both phases.

    python tools/live/camera_tracking_live.py --phase before
    python tools/live/camera_tracking_live.py --phase after [--tasks full]

Writes results_experiments/camera_<phase>_<stamp>/{samples.jsonl, summary.json, screenshots/}.
"""
import argparse, importlib.util, json, math, os, subprocess, sys, tempfile, time
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT)

VIEW_W, VIEW_H = 1314, 627                       # measured size of the Webots 3D view on this machine
SAMPLE_EVERY_STEPS = 4
SHOT_TIMES_S = (2.0, 8.0, 16.0, 30.0)            # simulated seconds into each task at which a screenshot is taken

SHORT = [
    ("navigate_kitchen", "go_to_room", {"room": "kitchen"}),
    ("turn_in_place", "turn", {"direction": "left", "degrees": 60}),
    ("clean_stroke", "clean_direction", {"direction": "forward", "steps": 2, "mode": "vacuum"}),
    ("navigate_living_room", "go_to_room", {"room": "living_room"}),
    ("approach_table_1", "go_to_table", {"table": 1}),
    ("select_red_box", "choose_box_colour", {"colour": "red", "table": 1}),
]
FULL = SHORT + [
    ("transfer_red_1_to_3", "transfer_chocolate_box", {"colour": "red", "from_table": 1, "to_table": 3, "experimental": True}),
    ("return_red", "return_chocolate_box", {"colour": "red", "experimental": True}),
]


def rotate(rot, v):
    ax, ay, az, ang = rot
    n = math.sqrt(ax * ax + ay * ay + az * az) or 1.0
    k = (ax / n, ay / n, az / n); c, s = math.cos(ang), math.sin(ang)
    dot = sum(k[i] * v[i] for i in range(3))
    cross = (k[1] * v[2] - k[2] * v[1], k[2] * v[0] - k[0] * v[2], k[0] * v[1] - k[1] * v[0])
    return [v[i] * c + cross[i] * s + k[i] * dot * (1 - c) for i in range(3)]


def view_angles(cam, rot, point):
    """(horizontal, vertical) angles of point from the camera's optical axis, in the camera frame (degrees)."""
    fwd, left, up = rotate(rot, (1, 0, 0)), rotate(rot, (0, 1, 0)), rotate(rot, (0, 0, 1))
    d = [point[i] - cam[i] for i in range(3)]
    x, y, z = (sum(d[i] * a[i] for i in range(3)) for a in (fwd, left, up))
    return math.degrees(math.atan2(-y, x)), math.degrees(math.atan2(z, x)), x


def old_viewpoint_module():
    src = subprocess.run(["git", "-C", ROOT, "show", "HEAD:orbit_ros/nao/viewpoint.py"], capture_output=True, text=True,
                         check=True, encoding="utf-8").stdout
    path = os.path.join(tempfile.mkdtemp(prefix="orbit_old_viewpoint_"), "viewpoint_head.py")
    with open(path, "w", encoding="utf-8") as fh:
        fh.write(src.replace("from . import house", "from orbit_ros.nao import house"))
    spec = importlib.util.spec_from_file_location("viewpoint_head", path)
    mod = importlib.util.module_from_spec(spec); spec.loader.exec_module(mod)
    return mod


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--phase", choices=("before", "after"), required=True)
    ap.add_argument("--tasks", choices=("short", "full"), default="short")
    a = ap.parse_args()
    stamp = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime())
    out = os.path.join(ROOT, "results_experiments", f"camera_{a.phase}_{stamp}")
    shots_dir = os.path.join(out, "screenshots"); os.makedirs(shots_dir, exist_ok=True)
    if a.phase == "before":
        os.environ["ORBIT_CAMERA"] = "manual"        # load_scene must not start the new tracker
    from orbit_ros.nao.humanoid import HumanoidSession
    from orbit_ros.nao import house
    from orbit_ros.nao.screenshot import capture_supervisor
    s = HumanoidSession(sim="webots", log_dir=False)
    s.load_scene("living_room")                      # setup
    if a.phase == "before":
        old = old_viewpoint_module()
        view = old.Viewpoint(s.nao)
        view.follow()                                # the previous 'follow' exactly as committed
        node = view._vp
    else:
        view = s._vp
        assert view is not None and view.tracking, "load_scene did not start the tracking camera"
        node = view._vp
    fields = {k: node.getField(k) for k in ("position", "orientation", "fieldOfView")}
    samples, rows = [], []
    fh = open(os.path.join(out, "samples.jsonl"), "w", encoding="utf-8")
    state = {"task": None, "t0": 0.0, "next_shot": 0, "last_cam": None, "n": 0}
    tracker = s.nao.view_hook                        # the new tracker's update (after) or None (before)

    def sample():
        if tracker is not None: tracker()
        state["n"] += 1
        if state["task"] is None: return
        cam, rot = fields["position"].getSFVec3f(), fields["orientation"].getSFRotation()
        fov = fields["fieldOfView"].getSFFloat() if fields["fieldOfView"] else 0.785398
        half_h = math.degrees(fov / 2); half_v = math.degrees(math.atan(math.tan(fov / 2) * VIEW_H / VIEW_W))
        p = s.nao.node.getPosition()
        hf, vf, xf = view_angles(cam, rot, (p[0], p[1], 0.0))
        hh, vh, xh = view_angles(cam, rot, (p[0], p[1], p[2] + 0.25))
        fwd = rotate(rot, (1, 0, 0))
        pitch = math.degrees(math.atan2(-fwd[2], math.hypot(fwd[0], fwd[1])))
        now = s.nao.sup.getTime()
        row = {"task": state["task"], "t": round(now - state["t0"], 2), "camera": [round(v, 3) for v in cam],
               "fov": round(fov, 3), "pitch_deg": round(pitch, 1),
               "robot_in_view": xf > 0 and xh > 0 and max(abs(hf), abs(hh)) <= half_h and max(abs(vf), abs(vh)) <= half_v,
               "robot_offset_deg": [round(hf, 1), round(vf, 1)],
               "distance_m": round(math.dist(cam, (p[0], p[1], p[2])), 2),
               "camera_in_robot_room": house.room_of(cam[0], cam[1]) == house.room_of(p[0], p[1]) and cam[2] < 2.4,
               "move_m": round(math.dist(cam, state["last_cam"]), 4) if state["last_cam"] else 0.0,
               "brush": getattr(s.nao, "brush_mode", None)}
        state["last_cam"] = list(cam)
        samples.append(row); fh.write(json.dumps(row) + "\n")
        if state["next_shot"] < len(SHOT_TIMES_S) and row["t"] >= SHOT_TIMES_S[state["next_shot"]]:
            name = f"camera_{a.phase}_{state['task']}_{state['next_shot'] + 1:02d}_t{int(SHOT_TIMES_S[state['next_shot']])}s.png"
            capture_supervisor(s.nao.sup, os.path.join(shots_dir, name))
            state["next_shot"] += 1

    s.nao.view_hook = sample
    for task_id, tool, args in (FULL if a.tasks == "full" else SHORT):
        state.update(task=task_id, t0=s.nao.sup.getTime(), next_shot=0)
        n0, w0 = len(samples), time.time()
        res = s.robot_call(tool, args)
        s.nao.step(16)                                # one more sample after the task ends
        end_name = f"camera_{a.phase}_{task_id}_end.png"
        capture_supervisor(s.nao.sup, os.path.join(shots_dir, end_name))
        rs = samples[n0:]
        rows.append({"task": task_id, "tool": tool, "status": res.get("status"), "message": str(res.get("message", ""))[:160],
                     "wall_s": round(time.time() - w0, 1), "samples": len(rs),
                     "robot_in_view_pct": round(100 * sum(r["robot_in_view"] for r in rs) / len(rs), 1) if rs else None,
                     "pitch_deg_median": sorted(r["pitch_deg"] for r in rs)[len(rs) // 2] if rs else None,
                     "pitch_deg_max": max(r["pitch_deg"] for r in rs) if rs else None,
                     "distance_m_median": sorted(r["distance_m"] for r in rs)[len(rs) // 2] if rs else None,
                     "camera_in_robot_room_pct": round(100 * sum(r["camera_in_robot_room"] for r in rs) / len(rs), 1) if rs else None,
                     "max_move_m": max(r["move_m"] for r in rs) if rs else None})
        print(json.dumps(rows[-1]), flush=True)
    state["task"] = None
    fh.close()
    n = len(samples)
    summary = {"phase": a.phase, "started_utc": stamp, "camera_code": "git HEAD viewpoint.py" if a.phase == "before" else "working tree",
               "samples": n, "robot_in_view_pct": round(100 * sum(r["robot_in_view"] for r in samples) / n, 1),
               "pitch_deg_median": sorted(r["pitch_deg"] for r in samples)[n // 2],
               "pitch_deg_max": max(r["pitch_deg"] for r in samples),
               "distance_m_median": sorted(r["distance_m"] for r in samples)[n // 2],
               "camera_in_robot_room_pct": round(100 * sum(r["camera_in_robot_room"] for r in samples) / n, 1),
               "tasks": rows}
    with open(os.path.join(out, "summary.json"), "w", encoding="utf-8") as f:
        json.dump(summary, f, indent=1)
    print(json.dumps({k: v for k, v in summary.items() if k != "tasks"}), flush=True)
    print("->", out)


if __name__ == "__main__":
    main()
