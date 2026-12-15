"""Capture a labelled household-object dataset from the NAO's top camera in the Webots house.

DATA COLLECTION ONLY: the robot is placed at sampled poses with the Supervisor (WebotsNao.set_pose, the same call scene
loading uses) so the camera sees the house from many positions. This is a camera rig, not a robot capability, and no
result of it is reported as navigation or manipulation.

For every sample: robot pose (free floor, >= 0.40 m from walls and floor-standing furniture), robot yaw, head pitch and
a lighting state (the eight fill lights scaled x0.35 / x1.0 / x1.6) are drawn from a seeded generator; the top camera
image is saved with its MEASURED pose (Supervisor: camera node position and orientation, fov, size); the labels are
computed from the house geometry for that pose (orbit_ros/nao/scene_labels.py) and saved as JSON and YOLO txt.
A sample whose robot is not upright after settling is discarded and recorded. Lights are restored at the end and the
scene reloaded.

    python tools/vision/capture_dataset_live.py [--per-room 70] [--yaws 3] [--seed 7] [--out datasets/household_v1]
Writes <out>/raw/<id>.png, <id>.json (pose, camera, light, labels) and capture_log.json.
"""
import argparse, json, math, os, random, sys, time
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT); os.chdir(ROOT)
from orbit_ros.nao import house, scene_labels
from orbit_ros.nao.humanoid import HumanoidSession

LIGHT_STATES = {"dim": 0.35, "normal": 1.0, "bright": 1.6}
HEAD_PITCHES = (-0.12, 0.08, 0.28)          # rad, positive looks down
CLEAR_M = 0.40


def free_floor(x, y):
    for x1, y1, x2, y2 in house.WALLS:
        px = min(max(x, min(x1, x2)), max(x1, x2)); py = min(max(y, min(y1, y2)), max(y1, y2))
        if math.hypot(x - px, y - py) < CLEAR_M: return False
    for it in house.ITEMS:
        # Raised non-obstacles (sink, plates, paintings, boxes on tables) are skipped; a floor-standing obstacle is never
        # skipped, whatever its "z" (fix #115, live 9 Dec: the washing machine has z 0.53 because its proto origin is
        # its centre, so the old "z > 0.3" test let a sample stand the robot inside it; the robot fell twice, the
        # physics state broke and HeadPitch read 572 rad).
        if (it["z"] > 0.3 and not it["obstacle"]) or it["sz"] < 0.03 or it["label"] in ("carpet", "home station deck"):
            continue
        dx = max(abs(x - it["x"]) - it["sx"] / 2, 0); dy = max(abs(y - it["y"]) - it["sy"] / 2, 0)
        if math.hypot(dx, dy) < CLEAR_M: return False
    return True


def sample_points(rng, room, n):
    x0, y0, x1, y1 = house.ROOMS[room][1]
    pts, tries = [], 0
    while len(pts) < n and tries < n * 200:
        tries += 1
        x, y = rng.uniform(x0, x1), rng.uniform(y0, y1)
        if free_floor(x, y) and all(math.hypot(x - a, y - b) > 0.25 for a, b in pts): pts.append((round(x, 3), round(y, 3)))
    return pts


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--per-room", type=int, default=70); ap.add_argument("--yaws", type=int, default=3)
    ap.add_argument("--seed", type=int, default=7); ap.add_argument("--out", default=os.path.join("datasets", "household_v1"))
    ap.add_argument("--resume", action="store_true",
                    help="keep samples already on disk (same seed: each is checked against the drawn pose) and capture the rest")
    a = ap.parse_args()
    raw = os.path.join(a.out, "raw"); os.makedirs(raw, exist_ok=True)
    resumed = 0
    old_log = os.path.join(a.out, "capture_log.json")
    if a.resume and os.path.exists(old_log):                # the earlier run's log is kept, not overwritten
        k = 1
        while os.path.exists(os.path.join(a.out, f"capture_log_run{k}.json")): k += 1
        os.replace(old_log, os.path.join(a.out, f"capture_log_run{k}.json"))
    rng = random.Random(a.seed)
    s = HumanoidSession(sim="webots", log_dir=False)
    s.load_scene("living_room")
    nao = s.nao
    lights = [l for l in (nao.sup.getFromDef(f"FILL_LIGHT_{k}") for k in range(16)) if l is not None]
    base = [l.getField("intensity").getSFFloat() for l in lights]
    log = {"started_utc": time.strftime("%Y%m%dT%H%M%SZ", time.gmtime()), "seed": a.seed, "per_room": a.per_room,
           "yaws": a.yaws, "fill_lights": len(lights), "fill_base_intensity": base, "samples": 0, "discarded": []}
    n = 0
    try:
        for room in house.ROOMS:
            for (x, y) in sample_points(rng, room, a.per_room):
                for _ in range(a.yaws):
                    yaw = rng.uniform(0, 360); pitch = rng.choice(HEAD_PITCHES); light = rng.choice(list(LIGHT_STATES))
                    for l, b in zip(lights, base): l.getField("intensity").setSFFloat(b * LIGHT_STATES[light])
                    sid = f"{room}_{n:05d}"
                    if a.resume and os.path.exists(os.path.join(raw, sid + ".png")) and os.path.exists(os.path.join(raw, sid + ".json")):
                        old = json.load(open(os.path.join(raw, sid + ".json")))
                        if old.get("sample_xy") != [x, y] or old.get("robot", {}).get("yaw_deg") != round(yaw, 1) or old.get("light") != light:
                            raise RuntimeError(f"--resume: {sid} on disk was taken at another pose; not overwriting it")
                        n += 1; resumed += 1
                        continue
                    nao.set_pose(x, y, yaw)
                    head = nao.joint_positions()["HeadPitch"]
                    cur = head["position_rad"]
                    if not head["min_rad"] - 0.05 <= cur <= head["max_rad"] + 0.05:
                        # a joint far outside its limits means the physics state is broken (it was, after a fall into
                        # furniture): stop cleanly instead of failing inside move_joints; the world must be reloaded
                        log["aborted"] = f"HeadPitch reads {cur:.2f} rad at {sid}: physics state invalid, reload the world"
                        print("ABORT", log["aborted"], flush=True)
                        return 2
                    for target in ((cur + pitch) / 2, pitch):          # move_joints allows at most 0.35 rad per move
                        nao.move_joints({"HeadPitch": target, "HeadYaw": 0.0}, 0.3, lambda: False)
                    nao.step(max(1, int(300 / nao.dt)))
                    p = nao.node.getPosition(); up = nao.node.getOrientation()[8]
                    if up < 0.9:
                        log["discarded"].append({"x": x, "y": y, "yaw": yaw, "why": f"not upright (cos {up:.2f})"})
                        s.load_scene(room); continue
                    png, w, h, fov, cam_pos, cam_R = nao.camera_view("CameraTop")
                    labels = scene_labels.label_view(cam_pos, cam_R, w, h, fov)
                    with open(os.path.join(raw, sid + ".png"), "wb") as f: f.write(png)
                    rec = {"id": sid, "room": room, "robot": {"x": round(p[0], 4), "y": round(p[1], 4), "yaw_deg": round(yaw, 1)},
                           "sample_xy": [x, y], "head_pitch_rad": pitch, "light": light,
                           "camera": {"position": [round(v, 5) for v in cam_pos], "orientation": [round(v, 6) for v in cam_R],
                                      "width": w, "height": h, "hfov": fov},
                           "labels": labels}
                    json.dump(rec, open(os.path.join(raw, sid + ".json"), "w"), indent=0)
                    n += 1
                    if n % 25 == 0: print(f"{n} images ({room})", flush=True)
    finally:
        for l, b in zip(lights, base): l.getField("intensity").setSFFloat(b)
        log["samples"] = n; log["kept_from_earlier_run"] = resumed
        json.dump(log, open(os.path.join(a.out, "capture_log.json"), "w"), indent=1)
        try: s.load_scene("living_room")                   # robot back at its start, lights as before
        except Exception as exc: print("reload failed:", exc, flush=True)
    print("CAPTURED", n, "images (kept from the earlier run:", resumed, "); discarded", len(log["discarded"]), flush=True)
    return 0


if __name__ == "__main__":
    from orbit_mcp_server import _WebotsControllerLock
    lock = _WebotsControllerLock().acquire()
    try:
        rc = main()
    finally:
        lock.release()
    sys.exit(rc)
