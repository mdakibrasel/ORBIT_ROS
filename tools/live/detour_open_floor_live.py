"""Live test: detour around an unmapped obstacle on OPEN floor (fix log #76).

The 5 Dec evidence runs put the unmapped box in or beside the kitchen doorway, where no way around exists, so the
correct answer there was a refusal. This test puts one unmapped 0.3 m box on the living-room route across open floor
(at least 0.7 m free on both sides), then calls the real go_to tool through HumanoidSession.robot_call. The robot
must see the box (camera or sonar), replan and reach the goal without touching it.

Scene setup only (never in product code): the box is inserted before the walk and removed afterwards; load_scene
resets the robot between trials. Each trial records the planner's first route, the result, replans, the measured
trajectory (Supervisor, every step block), the closest approach to the box and how far the box moved.

    python tools/live/detour_open_floor_live.py [along_m ...]      (default trials at 1.4, 2.0 and 2.6 m)
Writes results_experiments/detour_open_floor_<stamp>/ summary.json, one plot and trajectory per trial.
"""
import json, math, os, sys, time
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT); sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import evidence_capture_live as ev
from orbit_ros.nao import house

STAMP = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime())
OUT = os.path.join(ROOT, "results_experiments", f"detour_open_floor_{STAMP}")
ev.OUT = OUT
GOAL = (1.2, 2.95)              # open living-room floor, west of the coffee table / TV stand gap


def trial(s, tr, along):
    s.load_scene("living_room")
    start = s._pose()
    route0 = house.plan_path((start["x"], start["y"]), GOAL, s._boxes(), s.CLEAR)
    acc, at = 0.0, None
    for a, b in zip(route0, route0[1:]):
        d = math.hypot(b[0] - a[0], b[1] - a[1])
        if acc + d >= along:
            f = (along - acc) / d; at = (a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1])); break
        acc += d
    free = {name: s._ray(at[0], at[1], bearing, 2.0)[0] for name, bearing in (("north", 90), ("south", -90))}
    root = s.nao.sup.getRoot().getField("children")
    root.importMFNodeFromString(-1, "DEF DETOUR_BOX Solid { translation %.3f %.3f 0.15 children [ Shape { appearance "
                                "PBRAppearance { baseColor 0.85 0.35 0.1 roughness 1 metalness 0 } geometry Box { size 0.3 0.3 0.3 } } ] "
                                "boundingObject Box { size 0.3 0.3 0.3 } physics Physics { mass 2 } name \"detour box\" }" % at)
    box = s.nao.sup.getFromDef("DETOUR_BOX"); s.nao.step(10)
    tr.points, tr.on = [], True
    t0 = time.time()
    r = s.robot_call("go_to", {"x": GOAL[0], "y": GOAL[1]})
    tr.on = False
    bx, by, _ = box.getPosition()
    end = s._pose()
    info = {"along_m": along, "start": start, "goal": GOAL, "box_xy": [round(at[0], 3), round(at[1], 3)],
            "free_beside_box_m": free, "initial_route": route0, "result": ev.slim(r), "final_route": r.get("waypoints"),
            "replans": r.get("replans"), "wall_s": round(time.time() - t0, 1),
            "end_distance_to_goal_m": round(math.hypot(end["x"] - GOAL[0], end["y"] - GOAL[1]), 3),
            "min_distance_robot_to_box_centre_m": round(min(math.hypot(x - at[0], y - at[1]) for x, y in tr.points), 3) if tr.points else None,
            "box_moved_m": round(math.hypot(bx - at[0], by - at[1]), 3), "samples": len(tr.points),
            "detections": [d for d in s.detections][-5:]}
    info["plot"] = ev.plot(f"along_{along:.1f}_path.png", f"go_to{GOAL} with unmapped box {along} m along the route -> "
                           f"{r.get('status')}, {len(r.get('trail') or [])} motions, {r.get('replans', 0)} replans",
                           tr.points, r.get("waypoints"), box=at)
    with open(os.path.join(OUT, f"along_{along:.1f}_trajectory.json"), "w") as fh: json.dump(tr.points, fh)
    box.remove(); s.nao.step(5)
    return info


def main():
    os.makedirs(OUT, exist_ok=True)
    alongs = [float(a) for a in sys.argv[1:]] or [1.4, 2.0, 2.6]
    from orbit_ros.nao.humanoid import HumanoidSession
    s = HumanoidSession(sim="webots", log_dir=False)
    tr = ev.Tracker(s)
    summary = {"started_utc": STAMP, "goal": GOAL, "trials": []}
    for along in alongs:
        info = trial(s, tr, along)
        summary["trials"].append(info)
        json.dump(summary, open(os.path.join(OUT, "summary.json"), "w", encoding="utf-8"), indent=1, default=str)
        ok = (info["result"].get("status") == "ok" and info["box_moved_m"] < 0.01)
        print(json.dumps({"along": along, "status": info["result"].get("status"), "replans": info["replans"],
                          "end_to_goal": info["end_distance_to_goal_m"], "min_to_box": info["min_distance_robot_to_box_centre_m"],
                          "box_moved": info["box_moved_m"], "detour_ok": ok, "msg": str(info["result"].get("message"))[:160]}), flush=True)
    summary["passed"] = sum(1 for t in summary["trials"] if t["result"].get("status") == "ok" and t["box_moved_m"] < 0.01)
    json.dump(summary, open(os.path.join(OUT, "summary.json"), "w", encoding="utf-8"), indent=1, default=str)
    print("OUT", OUT, "passed", summary["passed"], "of", len(alongs))


if __name__ == "__main__":
    main()
