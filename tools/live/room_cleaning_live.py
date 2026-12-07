"""Live room-by-room cleaning test on the Webots NAO.

For each room: load_scene in that room (setup), then clean_room with the chosen pattern through robot_call, exactly as a client
would. Recorded from the session and from Webots:
  - coverage from the session's coverage grid: the share of the room's reachable floor cells (cells the brush plate can reach
    with the robot standing clear of walls and furniture) that the plate really passed over, and every missed cell with its
    distance to the nearest wall and furniture;
  - motions, wall time, guard vetoes, replans;
  - every 4th simulation step the brush plate's gap to walls and furniture where Webots has it (negative = overlap) and the
    robot's per-step movement (a jump > 5 cm would be a reset);
  - screenshots of the 3D view (unedited exportImage) during the clean and at the end, and a coverage map drawn from the grid:
    green = cleaned, red = reachable but missed, grey = not reachable with the plate, dark = furniture and walls.

    python tools/live/room_cleaning_live.py --pattern full|quick [--rooms living_room kitchen bedroom bathroom]

"quick" is the previous default (rows 1 m apart, 0.5 m from the walls). Writes results_experiments/rooms_<pattern>_<stamp>/.
"""
import argparse, json, math, os, sys, time
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT)

SHOT_EVERY_S = 300.0          # simulated seconds between screenshots during a clean


def coverage_map(path, s, house, CELL, room):
    from PIL import Image, ImageDraw
    (_, (x0, y0, x1, y1), _) = house.ROOMS[room]
    scale = 60; pad = 0.3
    W, H = int((x1 - x0 + 2 * pad) * scale), int((y1 - y0 + 2 * pad) * scale)
    img = Image.new("RGB", (W, H), (245, 245, 245)); d = ImageDraw.Draw(img)
    def px(x, y): return (x - x0 + pad) * scale, H - (y - y0 + pad) * scale
    cells = s._free_cells()
    for i in range(int((x0 - pad) / CELL), int((x1 + pad) / CELL) + 1):
        for j in range(int((y0 - pad) / CELL), int((y1 + pad) / CELL) + 1):
            cx, cy = (i + 0.5) * CELL, (j + 0.5) * CELL
            if house.room_of(cx, cy) != room: continue
            col = ((60, 170, 80) if (i, j) in s.covered else (215, 60, 50)) if cells.get((i, j)) == room else (190, 190, 190)
            a, b = px(i * CELL, (j + 1) * CELL); c, e = px((i + 1) * CELL, j * CELL)
            d.rectangle([a + 1, b + 1, c - 1, e - 1], fill=col)
    for o in house.obstacles():
        a, b = px(o["x"] - o["sx"] / 2, o["y"] + o["sy"] / 2); c, e = px(o["x"] + o["sx"] / 2, o["y"] - o["sy"] / 2)
        d.rectangle([a, b, c, e], fill=(70, 70, 80) if o.get("wall") else (120, 100, 85))
    d.text((6, 4), f"{room}: green cleaned, red missed, grey unreachable with the plate", fill=(0, 0, 0))
    img.save(path)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--pattern", choices=("full", "quick"), required=True)
    ap.add_argument("--rooms", nargs="*", default=None)
    a = ap.parse_args()
    stamp = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime())
    out = os.path.join(ROOT, "results_experiments", f"rooms_{a.pattern}_{stamp}")
    os.makedirs(out, exist_ok=True)
    from orbit_ros.nao import house
    from orbit_ros.nao.humanoid import HumanoidSession, HumanoidGuard, BRUSH_D, BRUSH_HALF_LEN, BRUSH_HALF_W, CELL
    from orbit_ros.nao.screenshot import capture_supervisor
    rooms = a.rooms or list(house.ROOMS)
    s = HumanoidSession(sim="webots", log_dir=False)
    nao, sup = s.nao, s.nao.sup
    probe = HumanoidGuard(); probe.brush = (BRUSH_D, BRUSH_HALF_LEN, BRUSH_HALF_W)
    obstacles, room_wh = house.obstacles(), (house.W, house.H)
    brush = sup.getFromDef("NAO_CLEANING_BRUSH")
    st = {"room": None, "n": 0, "last": None, "next_shot": 0.0, "shots": 0}
    real_step = sup.step

    def sample():
        st["n"] += 1
        if st["n"] % 4: return
        p = nao.node.getPosition()
        if st["last"] is not None:
            jump = math.hypot(p[0] - st["last"][0], p[1] - st["last"][1])
            st["max_step"] = max(st["max_step"], jump / 4)
        st["last"] = p
        if nao.brush_mode != "off":
            b = brush.getPosition(); R = brush.getOrientation(); yaw = math.atan2(R[3], R[0])
            gap, what = probe._plate_gap(b[0] - BRUSH_D * math.cos(yaw), b[1] - BRUSH_D * math.sin(yaw), yaw, room_wh, obstacles, [])
            if gap < st["min_gap"]: st["min_gap"], st["min_gap_with"] = gap, what if isinstance(what, str) else what.get("label")
            if gap < 0: st["overlap_samples"] += 1
        t = sup.getTime()
        if t >= st["next_shot"]:
            st["shots"] += 1; st["next_shot"] = t + SHOT_EVERY_S
            capture_supervisor(sup, os.path.join(out, f"{a.pattern}_{st['room']}_{st['shots']:02d}.png"))

    def step(dt):
        r = real_step(dt)
        if r != -1 and st["room"] is not None: sample()
        return r
    sup.step = step

    results = {}
    walls, obs = house.wall_boxes(), [o for o in house.obstacles() if not o.get("wall")]
    def gap_to(c, boxes):
        x, y = (c[0] + .5) * CELL, (c[1] + .5) * CELL
        return round(min(max(abs(x - o["x"]) - o["sx"] / 2, abs(y - o["y"]) - o["sy"] / 2) for o in boxes), 2)
    for room in rooms:
        s.load_scene(room)                                               # setup: the robot starts in the room
        s.covered.clear(); s.cleaning["swept"] = []
        st.update(room=room, last=None, max_step=0.0, min_gap=float("inf"), min_gap_with=None, overlap_samples=0,
                  next_shot=sup.getTime() + 5.0, shots=0)
        m0, v0, w0 = s.motions, s.calls["vetoed"], time.time()
        res = s.robot_call("clean_room", {"room": room, "pattern": a.pattern, "mode": "vacuum"})
        st["room"] = None
        capture_supervisor(sup, os.path.join(out, f"{a.pattern}_{room}_end.png"))
        coverage_map(os.path.join(out, f"{a.pattern}_{room}_coverage_map.png"), s, house, CELL, room)
        cells = [c for c, r in s._free_cells().items() if r == room]
        missed = [c for c in cells if c not in s.covered]
        results[room] = {"status": res.get("status"), "message": str(res.get("message", ""))[:200],
                         "reachable_cells": len(cells), "covered_pct": round(100 * (1 - len(missed) / len(cells)), 1),
                         "missed": [{"x": round((c[0] + .5) * CELL, 2), "y": round((c[1] + .5) * CELL, 2),
                                     "to_wall_m": gap_to(c, walls), "to_furniture_m": gap_to(c, obs)} for c in missed],
                         "motions": s.motions - m0, "wall_s": round(time.time() - w0, 1), "vetoes": s.calls["vetoed"] - v0,
                         "min_plate_gap_m": round(st["min_gap"], 3) if st["min_gap"] != float("inf") else None,
                         "min_plate_gap_with": st["min_gap_with"], "plate_overlap_samples": st["overlap_samples"],
                         "max_robot_step_m": round(st["max_step"], 4)}
        print(json.dumps({k: v for k, v in results[room].items() if k != "missed"}), flush=True)
        with open(os.path.join(out, "summary.json"), "w", encoding="utf-8") as fh:
            json.dump({"pattern": a.pattern, "started_utc": stamp, "rooms": results}, fh, indent=1)
    print("->", out, flush=True)


if __name__ == "__main__":
    main()
