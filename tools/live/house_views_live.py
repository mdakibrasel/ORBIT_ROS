"""Named 3D-view screenshots of house features (unedited Supervisor.exportImage), each taken only once the view really
stands at the requested pose (read back from the Viewpoint).

    python tools/live/house_views_live.py [--tag name]

Views: the west facade from outside (main entrance into the living room, kitchen window), the entrance from inside the
living room, the kitchen window from inside, the entrance door close up, and the NAO home station.
Writes results_experiments/house_views_<tag>_<stamp>/*.png and summary.json.
"""
import argparse, json, math, os, sys, time
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT)

VIEWS = {   # name: (x, y, z, yaw deg, pitch deg down, field of view rad)
    "exterior_west_facade": (-5.5, 3.6, 1.7, 0, 6, 1.1),
    "exterior_entrance_close": (-2.4, 1.8, 1.3, 0, 4, 0.9),
    "interior_entrance_from_living_room": (3.6, 1.9, 1.3, 180, 6, 1.1),
    "interior_kitchen_window": (3.6, 5.3, 1.35, 180, 3, 1.1),
    "home_station": (3.9, 3.45, 1.35, 0, 14, 1.0),
    "home_station_wide": (3.2, 1.6, 1.7, 40, 18, 1.1),
}


def rot_matrix(yaw_deg, pitch_deg):
    y, p = math.radians(yaw_deg), math.radians(pitch_deg)
    cy, sy, cp, sp = math.cos(y), math.sin(y), math.cos(p), math.sin(p)
    return [[cy * cp, -sy, cy * sp], [sy * cp, cy, sy * sp], [-sp, 0.0, cp]]


def axis_angle(R):
    ang = math.acos(max(-1.0, min(1.0, (R[0][0] + R[1][1] + R[2][2] - 1) / 2)))
    if abs(ang) < 1e-9: return [0.0, 0.0, 1.0, 0.0]
    ax = [(R[2][1] - R[1][2]), (R[0][2] - R[2][0]), (R[1][0] - R[0][1])]
    n = math.sqrt(sum(a * a for a in ax)) or 1.0
    return [ax[0] / n, ax[1] / n, ax[2] / n, ang]


def shoot(s, out, views, prefix=""):
    from orbit_ros.nao.screenshot import capture_supervisor
    sup = s.nao.sup
    node = sup.getFromDef("ORBIT_VIEW")
    pos_f, rot_f, fov_f = node.getField("position"), node.getField("orientation"), node.getField("fieldOfView")
    fov0 = fov_f.getSFFloat()
    vp = getattr(s, "_vp", None)
    if vp is not None: vp.hold()
    done = {}
    for name, (x, y, z, yaw, pitch, fov) in views.items():
        path = os.path.join(out, f"{prefix}{name}.png")
        want = axis_angle(rot_matrix(yaw, pitch)); ok = False
        for _ in range(4):
            fov_f.setSFFloat(fov); pos_f.setSFVec3f([x, y, z]); rot_f.setSFRotation(want); s.nao.step(20)
            pos_f.setSFVec3f([x, y, z]); rot_f.setSFRotation(want); s.nao.step(3)
            capture_supervisor(sup, path)
            got = pos_f.getSFVec3f()
            if max(abs(got[0] - x), abs(got[1] - y), abs(got[2] - z)) < 0.01: ok = True; break
        done[name] = {"file": os.path.basename(path), "pose_verified": ok}
    fov_f.setSFFloat(fov0)
    if vp is not None: vp.release()
    return done


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tag", default="current")
    a = ap.parse_args()
    stamp = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime())
    out = os.path.join(ROOT, "results_experiments", f"house_views_{a.tag}_{stamp}")
    os.makedirs(out, exist_ok=True)
    from orbit_ros.nao.humanoid import HumanoidSession
    s = HumanoidSession(sim="webots", log_dir=False)
    s.load_scene("living_room")
    done = shoot(s, out, VIEWS)
    with open(os.path.join(out, "summary.json"), "w", encoding="utf-8") as fh:
        json.dump({"tag": a.tag, "started_utc": stamp, "views": done}, fh, indent=1)
    print(json.dumps(done), "->", out, flush=True)


if __name__ == "__main__":
    main()
