"""Live full-house cleaning experiment (Webots, real NAO controller, no teleport during the task).

Runs clean_house(pattern="full") through the normal robot_call path (validation, guard, motion) from the living-room start
and records, from the session's coverage grid and the Supervisor:
  - per-room coverage of the brush-reachable free floor and whether the 90 % target is met,
  - how much of the free floor is brush-reachable at all (the rest is under furniture clearance or unreachable),
  - motions, wall time, skipped sweep points, the brush position check, falls and safety vetoes,
  - before / during / after screenshots (ORBIT_EXPERIMENT_SHOTS) and a plot of the measured coverage grid.

    python tools/live/clean_house_full_live.py [--mode vacuum] [--rooms kitchen bedroom]

Writes results_experiments/clean_full_<stamp>/{result.json, coverage_grid.png, screenshots/}.
"""
import argparse, json, math, os, sys, time
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT)


def coverage_plot(s, path):
    from PIL import Image, ImageDraw
    from orbit_ros.nao import house
    from orbit_ros.nao.humanoid import CELL
    scale = 6                                     # pixels per 20 cm cell side: 50 x 40 cells -> 300 x 240 px, upscaled
    w, h = int(house.W / CELL), int(house.H / CELL)
    im = Image.new("RGB", (w * scale, h * scale), (40, 40, 40)); d = ImageDraw.Draw(im)
    free = s._free_cells()
    for i in range(w):
        for j in range(h):
            if (i, j) in free:
                colour = (60, 170, 80) if (i, j) in s.covered else (210, 70, 60)
            else:
                colour = (90, 90, 90)
            y = (h - 1 - j) * scale
            d.rectangle([i * scale, y, i * scale + scale - 1, y + scale - 1], fill=colour)
    for x1, y1, x2, y2 in house.WALLS:
        d.line([x1 / CELL * scale, (h - y1 / CELL) * scale, x2 / CELL * scale, (h - y2 / CELL) * scale], fill=(255, 255, 255), width=2)
    im.resize((im.width * 3, im.height * 3), Image.NEAREST).save(path)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--mode", default="vacuum"); ap.add_argument("--rooms", nargs="*", default=None)
    a = ap.parse_args()
    stamp = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime())
    exp = f"clean_full_{stamp}"
    out = os.path.join(ROOT, "results_experiments", exp); os.makedirs(out, exist_ok=True)
    os.environ["ORBIT_EXPERIMENT_SHOTS"] = exp
    from orbit_ros.nao.humanoid import HumanoidSession, CELL
    from orbit_ros.nao import house
    s = HumanoidSession(sim="webots", log_dir=False)
    s.load_scene("living_room")                              # setup: start pose (before the task)
    from orbit_ros.nao.experiment_shots import ExperimentCamera
    cam = ExperimentCamera(s, exp, out_root=out)
    s._exp_cam = cam
    cam.shot("T000_setup", "before_cleaning")
    t0, m0 = time.time(), s.motions
    results = []
    if a.rooms:
        for room in a.rooms:
            r = s.robot_call("clean_room", {"room": room, "pattern": "full", "mode": a.mode})
            results.append({"room": room, "status": r["status"], "message": r.get("message")})
            if r["status"] not in ("ok", "failed"): break
    else:
        r = s.robot_call("clean_house", {"pattern": "full", "mode": a.mode})
        results.append({"room": "all", "status": r["status"], "message": r.get("message")})
    cov = s.coverage_report("full")
    free = s._free_cells()
    floor_cells = {}
    for i in range(int(house.W / CELL)):
        for j in range(int(house.H / CELL)):
            room = house.room_of((i + 0.5) * CELL, (j + 0.5) * CELL)
            if room: floor_cells[room] = floor_cells.get(room, 0) + 1
    per_room = {room: {**cov["rooms"][room], "reachable_cells": sum(1 for r_ in free.values() if r_ == room),
                       "room_cells": floor_cells.get(room, 0)} for room in house.ROOMS}
    result = {"experiment_id": exp, "pattern": "full", "mode": a.mode, "results": results,
              "wall_s": round(time.time() - t0, 1), "motions": s.motions - m0, "coverage": cov, "per_room": per_room,
              "skipped_sweep_points": s.sweep_skipped, "brush": s.brush_check(), "pose_after": s._pose(),
              "bumps": [(b.get("label"), b["x"], b["y"]) for b in s.bumps],
              "corners": s.cleaning.get("corners", []), "accuracy": s.accuracy_report()}
    json.dump(result, open(os.path.join(out, "result.json"), "w", encoding="utf-8"), indent=1, default=str)
    coverage_plot(s, os.path.join(out, "coverage_grid.png"))
    cam.shot("T999_done", "after_cleaning")
    print(json.dumps({k: result[k] for k in ("results", "wall_s", "motions", "per_room", "skipped_sweep_points")}, default=str), flush=True)


if __name__ == "__main__":
    main()
