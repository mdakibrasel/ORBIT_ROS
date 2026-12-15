"""Live speed benchmark: how fast can the NAO turn and side-step, and how fast does the simulation run?

The walking clips are Cyberbotics' recorded NAO motions. Playing a clip faster (WebotsNao.GAIT_TIME_SCALE) is safe only
below the motors' velocity limits (WebotsNao._time_scale caps every scale at 95 % of each joint's maxVelocity) AND if the
robot stays balanced. The second part can only be measured live, so this script measures it before any faster scale is used.

From an open spot (the point of the living room with the most clearance, reached by a normal walk), it plays every
motion in MOTIONS at every scale in SCALES, REPEATS times. Each left motion is followed by its right partner, so the robot
stays in place. For each play it records:
- the simulated duration;
- the achieved yaw change (turns) or displacement (side steps), measured by the Supervisor;
- the peak body tilt and whether the robot fell.
After a fall the robot stands up, and that motion is not tried at any higher scale. The real-time factor (simulated
seconds per wall second) is measured over the whole run.

    python tools/live/speed_benchmark_live.py [--repeats 3]

-> results_experiments/speed_benchmark_<stamp>/trials.jsonl, summary.json
"""
import argparse, json, math, os, sys, time
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT); os.chdir(ROOT)

MOTIONS = [("turn_left_40", "turn_right_40"), ("turn_left_60", "turn_right_60"), ("side_left", "side_right")]
SCALES = [1.0, 1.3, 1.6]
TURN = {"turn_left_40": 40, "turn_right_40": -40, "turn_left_60": 60, "turn_right_60": -60}


def wrap(a): return (a + 180) % 360 - 180


def open_spot(house, room="living_room", res=0.1):
    """The free point of `room` farthest from every wall and obstacle box (x, y, clearance)."""
    _s, (x0, y0, x1, y1), _f = house.ROOMS[room]
    obs = house.obstacles(); best = None
    for i in range(int((x1 - x0) / res)):
        for j in range(int((y1 - y0) / res)):
            x, y = x0 + (i + 0.5) * res, y0 + (j + 0.5) * res
            c = min(max(abs(x - o["x"]) - o["sx"] / 2, abs(y - o["y"]) - o["sy"] / 2) for o in obs)
            if best is None or c > best[2]: best = (x, y, c)
    return best


WALK_ROUTE = ("kitchen", "bedroom", "living_room")


def walk_ab(s, out):
    """The same room-to-room walk from the same start with HumanoidSession.LONG_STRIDE_LOOKAHEAD off, then on.
    Records per leg: status, simulated and wall time, motions, long strides, falls and the final pose."""
    from orbit_ros.nao.humanoid import HumanoidSession
    rows = []
    for flag in (False, True):
        HumanoidSession.LONG_STRIDE_LOOKAHEAD = flag
        s.load_scene("living_room")
        for room in WALK_ROUTE:
            t, w = s.nao.sup.getTime(), time.time()
            r = s._t_go_to_room(room)
            trail = r.get("trail") or []
            p = s._pose()
            row = {"lookahead": flag, "room": room, "status": r.get("status"), "message": str(r.get("message"))[:160],
                   "sim_s": round(s.nao.sup.getTime() - t, 1), "wall_s": round(time.time() - w, 1),
                   "motions": len(trail), "forward_long": trail.count("forward_long"), "forward": trail.count("forward"),
                   "fallen": p["fallen"], "pose": [p["x"], p["y"], p["yaw_deg"]], "room_reached": p["room"]}
            rows.append(row); print("WALK", json.dumps(row), flush=True)
            if r.get("status") != "ok" or p["fallen"]: break
    HumanoidSession.LONG_STRIDE_LOOKAHEAD = False
    summ = {}
    for flag in (False, True):
        legs = [r for r in rows if r["lookahead"] == flag]
        summ[str(flag)] = {"legs_ok": sum(r["status"] == "ok" for r in legs), "legs": len(legs),
                           "sim_s": round(sum(r["sim_s"] for r in legs), 1), "wall_s": round(sum(r["wall_s"] for r in legs), 1),
                           "motions": sum(r["motions"] for r in legs), "forward_long": sum(r["forward_long"] for r in legs),
                           "falls": sum(r["fallen"] for r in legs)}
    json.dump({"rows": rows, "summary": summ}, open(os.path.join(out, "walk_ab.json"), "w", encoding="utf-8"), indent=1)
    print("WALK_SUMMARY", json.dumps(summ), flush=True)


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--repeats", type=int, default=3)
    ap.add_argument("--walk", action="store_true", help="also run the long-stride look-ahead A/B walk")
    a = ap.parse_args()
    from orbit_ros.nao import house
    from orbit_ros.nao.humanoid import HumanoidSession
    stamp = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime())
    out = os.path.join("results_experiments", f"speed_benchmark_{stamp}"); os.makedirs(out, exist_ok=True)
    s = HumanoidSession(sim="webots", log_dir=False)
    s.load_scene("living_room")
    nao = s.nao
    x, y, c = open_spot(house)
    walk = s._t_go_to(round(x, 2), round(y, 2))
    print("OPEN SPOT", round(x, 2), round(y, 2), "clearance", round(c, 2), "walk", walk.get("status"), flush=True)
    log = open(os.path.join(out, "trials.jsonl"), "w", encoding="utf-8")
    wall0, sim0 = time.time(), nao.sup.getTime()
    summary, banned = {}, set()
    for pair in MOTIONS:
        for scale in SCALES:
            for rep in range(a.repeats):
                for motion in pair:
                    if motion in banned: continue
                    nao.GAIT_TIME_SCALE = {motion: scale} if scale > 1.0 else {}
                    loaded = nao._motions.get(motion) or nao._load_motion(motion)
                    applied = nao._time_scale(motion, *loaded)
                    p0 = nao.node.getPosition(); yaw0 = nao._yaw_deg(); t0 = nao.sup.getTime(); w0 = time.time()
                    tilt = 0.0; err = None
                    try:
                        nao.play(motion)
                    except Exception as exc:                       # a motion refused or interrupted is a result, not a crash
                        err = str(exc)[:200]
                    R = nao.node.getOrientation(); tilt = math.degrees(math.acos(max(-1.0, min(1.0, R[8]))))
                    p1 = nao.node.getPosition(); yaw1 = nao._yaw_deg(); fallen = R[8] < 0.5
                    row = {"motion": motion, "scale_asked": scale, "scale_applied": round(applied, 3), "rep": rep,
                           "sim_s": round(nao.sup.getTime() - t0, 3), "wall_s": round(time.time() - w0, 2),
                           "yaw_deg": round(wrap(yaw1 - yaw0), 2), "move_m": round(math.hypot(p1[0] - p0[0], p1[1] - p0[1]), 4),
                           "tilt_end_deg": round(tilt, 2), "fallen": fallen, "error": err}
                    if motion in TURN: row["yaw_error_deg"] = round(abs(row["yaw_deg"] - TURN[motion]), 2)
                    log.write(json.dumps(row) + "\n"); log.flush(); print(json.dumps(row), flush=True)
                    summary.setdefault(f"{motion}@{scale}", []).append(row)
                    if fallen or err:
                        banned.add(motion)
                        if fallen:
                            up = s.robot_call("stand_up", {})
                            print("STAND_UP", up.get("status"), flush=True)
    nao.GAIT_TIME_SCALE = {}
    rtf = (nao.sup.getTime() - sim0) / max(1e-6, time.time() - wall0)
    # Rendering load: the same 1.0x turns with the 3D view refreshed at the world's FPS, then at 20 fps. Physics (basicTimeStep
    # 20 ms), the robot cameras and the motions are unchanged; only how often Webots redraws its main window differs.
    fps_check = {}
    wi = nao.sup.getRoot().getField("children")
    info = next((wi.getMFNode(i) for i in range(wi.getCount()) if wi.getMFNode(i).getTypeName() == "WorldInfo"), None)
    fps_field = info.getField("FPS") if info is not None else None
    if fps_field is not None:
        fps0 = fps_field.getSFFloat()
        mode0 = nao.sup.simulationGetMode()
        for label, fps, mode in (("realtime_fps%g" % fps0, fps0, mode0), ("realtime_fps20", 20.0, mode0),
                                 ("fast_fps20", 20.0, nao.sup.SIMULATION_MODE_FAST)):
            fps_field.setSFFloat(fps); nao.sup.simulationSetMode(mode); nao.step(5)
            w, t = time.time(), nao.sup.getTime()
            for motion in ("turn_left_40", "turn_right_40") * 3:
                if "turn_left_40" in banned: break
                nao.play(motion)
            fps_check[label] = round((nao.sup.getTime() - t) / max(1e-6, time.time() - w), 3)
            print("FPS", label, "real-time factor", fps_check[label], flush=True)
        fps_field.setSFFloat(fps0); nao.sup.simulationSetMode(mode0)
    agg = {}
    for k, rows in summary.items():
        agg[k] = {"n": len(rows), "falls": sum(r["fallen"] for r in rows), "errors": sum(bool(r["error"]) for r in rows),
                  "scale_applied": rows[0]["scale_applied"], "sim_s_mean": round(sum(r["sim_s"] for r in rows) / len(rows), 3),
                  "yaw_error_deg_max": max((r.get("yaw_error_deg", 0) for r in rows), default=None),
                  "move_m_mean": round(sum(r["move_m"] for r in rows) / len(rows), 4),
                  "tilt_end_deg_max": max(r["tilt_end_deg"] for r in rows)}
    res = {"stamp": stamp, "open_spot": [round(x, 2), round(y, 2), round(c, 2)], "repeats": a.repeats,
           "real_time_factor": round(rtf, 3), "real_time_factor_by_view_fps": fps_check, "per_motion_scale": agg, "banned_after_fall_or_error": sorted(banned)}
    json.dump(res, open(os.path.join(out, "summary.json"), "w", encoding="utf-8"), indent=1)
    print("SUMMARY", json.dumps({"rtf": res["real_time_factor"], "banned": res["banned_after_fall_or_error"]}), "->", out, flush=True)
    if a.walk:
        walk_ab(s, out)


if __name__ == "__main__":
    main()
