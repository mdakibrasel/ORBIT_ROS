"""Cleaning coverage benchmark: every room on its own, then the whole house, from the living-room start (the dock).

    python tools/live/coverage_benchmark.py --sim fake  --label before
    python tools/live/coverage_benchmark.py --sim webots --label after --rooms kitchen bedroom

Each room run uses a fresh session (load_scene living_room, then clean_room(room, pattern)), so rooms do not share
coverage. The house run is one clean_house(pattern) call. Coverage is the session's own measured grid: a 0.2 m cell
counts only when its centre passed under the brush plate at the measured robot pose, out of the cells the plate can
reach from a standable spot (cells under furniture or beyond reach are not in the denominator and never counted).

Output: results_experiments/coverage_<label>_<sim>_<stamp>/ results.json, <run>_map.png (covered / missed / not reachable)
"""
import argparse, json, math, os, sys, time
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT)
from orbit_ros.nao import house
from orbit_ros.nao import humanoid as hm


def draw_map(s, path, title):
    from PIL import Image, ImageDraw
    cells, covered = s._free_cells(), s.covered
    W, H = s.room; k = 60
    im = Image.new("RGB", (int(W * k) + 1, int(H * k) + 1 + 24), "white"); d = ImageDraw.Draw(im)
    ni, nj = int(W / hm.CELL), int(H / hm.CELL)
    for i in range(ni):
        for j in range(nj):
            x0, y1 = i * hm.CELL * k, (H - j * hm.CELL) * k + 24
            box = [x0, y1 - hm.CELL * k, x0 + hm.CELL * k - 1, y1 - 1]
            if (i, j) in covered: col = (64, 170, 110)
            elif (i, j) in cells: col = (220, 70, 60)
            else: col = (215, 215, 215)
            d.rectangle(box, fill=col)
    for o in house.obstacles():
        if o.get("wall"): col = (40, 40, 40)
        else: col = (120, 120, 120)
        x0, x1 = (o["x"] - o["sx"] / 2) * k, (o["x"] + o["sx"] / 2) * k
        y0, y1 = (H - o["y"] - o["sy"] / 2) * k + 24, (H - o["y"] + o["sy"] / 2) * k + 24
        d.rectangle([x0, y0, x1, y1], outline=col, width=2)
    d.text((6, 5), title + "   green: cleaned   red: reachable, missed   grey: not reachable by the brush", fill="black")
    im.save(path)


def summary(s, pattern):
    cov = s.coverage_report(pattern); cells = s._free_cells()
    rooms = {}
    for room in house.ROOMS:
        total = [c for c, r in cells.items() if r == room]
        done = [c for c in total if c in s.covered]
        rooms[room] = {"reachable_cells": len(total), "cleaned_cells": len(done),
                       "coverage": round(len(done) / len(total), 4) if total else None,
                       "cleaned_m2": round(len(done) * hm.CELL ** 2, 2), "missed_m2": round((len(total) - len(done)) * hm.CELL ** 2, 2),
                       # cell centres (m) of the reachable cells the plate never passed over: where to look next
                       "missed_cells_xy": sorted([round((i + 0.5) * hm.CELL, 2), round((j + 0.5) * hm.CELL, 2)]
                                                 for (i, j) in total if (i, j) not in s.covered)}
    return {"rooms": rooms, "house_coverage": cov["house_covered"], "skipped_sweep_points": s.sweep_skipped}


_BACKEND = None          # Webots allows one Supervisor per controller process: every run reuses the first one


def run(args, label, fn):
    global _BACKEND
    s = hm.HumanoidSession(sim=args.sim, log_dir=False, max_calls=100000, memory=False, backend=_BACKEND)
    s.load_scene("living_room")
    _BACKEND = s.nao
    t0, sim0 = time.time(), (s.nao.sup.getTime() if args.sim == "webots" else None)
    r = fn(s)
    out = {"status": r["status"], "message": r.get("message"), "wall_s": round(time.time() - t0, 1),
           "sim_s": round(s.nao.sup.getTime() - sim0, 1) if sim0 is not None else None,
           "motions": len(getattr(s, "motion_log", []) or []) or None, **summary(s, args.pattern)}
    draw_map(s, os.path.join(args.out, f"{label}_map.png"), f"{label} ({args.sim}, {args.pattern})")
    if args.sim == "webots":
        try: s.nao.set_brush_mode("off")
        except Exception: pass
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--sim", default="fake", choices=("fake", "webots"))
    ap.add_argument("--label", default="run")
    ap.add_argument("--pattern", default="full", choices=("full", "quick"))
    ap.add_argument("--rooms", nargs="*", default=list(house.ROOMS))
    ap.add_argument("--no-house", action="store_true")
    args = ap.parse_args()
    args.out = os.path.join(ROOT, "results_experiments",
                            f"coverage_{args.label}_{args.sim}_{time.strftime('%Y%m%dT%H%M%SZ', time.gmtime())}")
    os.makedirs(args.out, exist_ok=True)
    results = {"pattern": args.pattern, "sim": args.sim, "label": args.label, "rooms": {}}
    for room in args.rooms:
        res = run(args, room, lambda s, room=room: s.robot_call("clean_room", {"room": room, "pattern": args.pattern}))
        results["rooms"][room] = {k: v for k, v in res.items() if k != "rooms"} | {"this_room": res["rooms"][room]}
        print(f"{room:12s} {res['status']:7s} coverage {res['rooms'][room]['coverage']}  "
              f"({res['rooms'][room]['cleaned_cells']}/{res['rooms'][room]['reachable_cells']} cells)  wall {res['wall_s']} s",
              flush=True)
        json.dump(results, open(os.path.join(args.out, "results.json"), "w"), indent=1)
    if not args.no_house:
        res = run(args, "house", lambda s: s.robot_call("clean_house", {"pattern": args.pattern}))
        results["house"] = res
        print(f"house        {res['status']:7s} coverage {res['house_coverage']}  wall {res['wall_s']} s", flush=True)
        for room, r in res["rooms"].items(): print(f"   {room:12s} {r['coverage']}  ({r['cleaned_cells']}/{r['reachable_cells']})")
    json.dump(results, open(os.path.join(args.out, "results.json"), "w"), indent=1)
    print(args.out)


if __name__ == "__main__":
    main()
