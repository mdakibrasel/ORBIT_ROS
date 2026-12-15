"""Live check of fix log #79: a box left in the hand by a process that ended during a transfer is released at the next
scene start.

Part "hold" (a child process): load_scene, then the real transfer_chocolate_box red 1 -> 3 through robot_call in a thread;
as soon as the session's carry state is set (the box is gripped and lifted), the process records the box and hand
positions and ends with os._exit (as a crashed or killed MCP server would), without placing or releasing the box.
Part "check" (this process, afterwards): a new session calls load_scene and records what it reports
(released_box_from_earlier_process) and the measured box position, then runs test_grasp on open floor to show the hand
works again. Nothing is moved by the script; every number is measured by the Supervisor.

    python tools/live/stray_box_live.py
Writes results_experiments/stray_box_<stamp>/ summary.json, hold.json, check.json
"""
import json, math, os, subprocess, sys, threading, time
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT); os.chdir(ROOT)


def box_state(s, colour="red"):
    nodes = s.nao._named_root_nodes()
    from orbit_ros.nao import house
    out = []
    for i, it in enumerate(house.ITEMS):
        if it["label"] == f"{colour} chocolate box":
            n = nodes.get(f"{it['label'].replace(' ', '_')}_{i}")
            if n is not None:
                c = s.nao._box_center(n)
                out.append({"center": [round(v, 3) for v in c],
                            "to_hand_m": round(math.dist(c, s.nao._right_grasp_center()), 3)})
    return out


def all_boxes(s):
    """Every chocolate box in the house: {node name: centre} (Supervisor), to show that nothing else is moved."""
    nodes = s.nao._named_root_nodes()
    from orbit_ros.nao import house
    out = {}
    for i, it in enumerate(house.ITEMS):
        if it["label"].endswith(" chocolate box"):
            name = f"{it['label'].replace(' ', '_')}_{i}"
            if nodes.get(name) is not None:
                out[name] = [round(v, 4) for v in s.nao._box_center(nodes[name])]
    return out


def hold(out):
    from orbit_ros.nao.humanoid import HumanoidSession
    s = HumanoidSession(sim="webots", log_dir=False)
    s.load_scene("living_room")
    from tools.live._box_setup import reset_boxes_to_home
    setup_reset = reset_boxes_to_home(s)        # SETUP: an earlier crashed run may have left the red box tipped over
    res = {}
    th = threading.Thread(target=lambda: res.update(r=s.robot_call(
        "transfer_chocolate_box", {"colour": "red", "from_table": 1, "to_table": 3, "experimental": True})), daemon=True)
    t0 = time.time(); th.start()
    while th.is_alive() and s._carry_state is None and time.time() - t0 < 900:
        time.sleep(0.2)
    rec = {"setup_boxes_reset_to_home": setup_reset, "carry_state_set": s._carry_state is not None, "seconds": round(time.time() - t0, 1)}
    if s._carry_state is not None:
        time.sleep(2.0)
        try:
            rec.update(connector_locked=s.nao.hand_connector().isLocked(), boxes=box_state(s), pose=s._pose(),
                       all_boxes=all_boxes(s))
        except Exception as exc:
            rec["measure_error"] = f"{type(exc).__name__}: {exc}"
    else:
        rec["transfer_result"] = res.get("r")
    json.dump(rec, open(os.path.join(out, "hold.json"), "w", encoding="utf-8"), indent=1, default=str)
    print("HOLD", json.dumps(rec, default=str), flush=True)
    os._exit(0)                                 # end the process while the box is held (no release, no cleanup)


def check(out):
    from orbit_ros.nao.humanoid import HumanoidSession
    s = HumanoidSession(sim="webots", log_dir=False)
    r = s.load_scene("living_room")
    rec = {"load_scene_released": r.get("released_box_from_earlier_process"), "pose": r.get("pose")}
    rec["boxes_after_load_scene"] = box_state(s)
    rec["all_boxes_after_load_scene"] = all_boxes(s)
    s.robot_call("go_to", {"x": 2.6, "y": 2.9})
    g = s.robot_call("test_grasp", {"experimental": True})
    rec["test_grasp_after"] = {"status": g.get("status"), "message": g.get("message"),
                               "lift_m": (g.get("data") or {}).get("lift_m")}
    json.dump(rec, open(os.path.join(out, "check.json"), "w", encoding="utf-8"), indent=1, default=str)
    print("CHECK", json.dumps(rec, default=str), flush=True)
    return rec


def main():
    if len(sys.argv) > 2 and sys.argv[1] == "--hold":
        return hold(sys.argv[2])
    stamp = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime())
    out = os.path.join("results_experiments", f"stray_box_{stamp}")
    os.makedirs(out, exist_ok=True)
    from orbit_mcp_server import _WebotsControllerLock
    lock = _WebotsControllerLock().acquire()
    try:
        p = subprocess.run([sys.executable, os.path.abspath(__file__), "--hold", out], timeout=1200)
    finally:
        lock.release()
    time.sleep(3)
    lock = _WebotsControllerLock().acquire()
    try:
        held = json.load(open(os.path.join(out, "hold.json"), encoding="utf-8"))
        rec = check(out)
    finally:
        lock.release()
    after = rec.get("boxes_after_load_scene") or []
    before_all, after_all = held.get("all_boxes") or {}, rec.get("all_boxes_after_load_scene") or {}
    released_names = {r.get("box") for r in (rec.get("load_scene_released") or [])}
    moved = {n: round(math.dist(before_all[n], after_all[n]), 4) for n in before_all if n in after_all
             and math.dist(before_all[n], after_all[n]) > 0.005}
    summary = {"started_utc": stamp, "hold_exit_code": p.returncode, "held": held,
               "released_at_scene_start": bool(rec.get("load_scene_released")),
               "box_left_hand": bool(after) and all(b["to_hand_m"] > 0.10 for b in after),
               "released_boxes": sorted(released_names),
               "boxes_compared": len(set(before_all) & set(after_all)),
               "boxes_moved_more_than_5mm": moved,
               "only_the_held_box_moved": all(n.startswith("red_chocolate_box") for n in moved) and len(moved) <= 1,
               "test_grasp_after": rec.get("test_grasp_after")}
    json.dump(summary, open(os.path.join(out, "summary.json"), "w", encoding="utf-8"), indent=1, default=str)
    print("SUMMARY", json.dumps(summary, default=str), "OUT", out, flush=True)


if __name__ == "__main__":
    main()
