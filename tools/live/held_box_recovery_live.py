"""Live test of fix log #102: a box left in the hand over the floor by a process that ended is carried home by the next
session, never dropped.

    python tools/live/held_box_recovery_live.py            # both parts, each in its own process
    python tools/live/held_box_recovery_live.py --part crash --out DIR    # (internal)
    python tools/live/held_box_recovery_live.py --part recover --out DIR  # (internal)

Part "crash" reproduces the 8 Dec incident: setup puts every box at its world-file home (experiment setup, recorded);
transfer_chocolate_box blue 3 -> 4 runs and, once the box has been carried 8 motions with open floor under it, the
process ends at once (os._exit, as box_routes4 ended with the box in the hand). Part "recover" is a NEW process: it only
calls load_scene, which before #102 let the box fall where the hand was. Measured from the Supervisor: where the box is
before and after, every other box (must not move > 5 mm), whether the box is upright on table 3, the load_scene report.
Nothing is teleported in the recovery; the result is whatever the physics shows.
Output: results_experiments/held_box_recovery_<stamp>/ summary.json, crash.json, recover.json, *.png
"""
import argparse, json, math, os, subprocess, sys, time
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT); os.chdir(ROOT)
sys.path.insert(0, os.path.join(ROOT, "tools", "live"))

ap = argparse.ArgumentParser(); ap.add_argument("--part", default="all"); ap.add_argument("--out", default=None)
a = ap.parse_args()
OUT = a.out or os.path.join(ROOT, "results_experiments", "held_box_recovery_" + time.strftime("%Y%m%dT%H%M%SZ", time.gmtime()))
os.makedirs(OUT, exist_ok=True)

if a.part == "all":
    env = dict(os.environ, PYTHONIOENCODING="utf-8")
    r1 = subprocess.call([sys.executable, "-u", __file__, "--part", "crash", "--out", OUT], env=env)
    time.sleep(3.0)
    r2 = subprocess.call([sys.executable, "-u", __file__, "--part", "recover", "--out", OUT], env=env)
    parts = {p: (json.load(open(os.path.join(OUT, f"{p}.json"))) if os.path.exists(os.path.join(OUT, f"{p}.json")) else None)
             for p in ("crash", "recover")}
    rec = parts["recover"] or {}
    checks = rec.get("checks", {})
    summary = {"exit_codes": [r1, r2], "checks": checks, "passed": sum(bool(v) for v in checks.values()), "total": len(checks), **parts}
    json.dump(summary, open(os.path.join(OUT, "summary.json"), "w"), indent=1, default=str)
    print(f"{summary['passed']}/{summary['total']} checks passed\nOUT {OUT}", flush=True)
    sys.exit(0 if checks and all(checks.values()) else 1)

from orbit_ros.nao.humanoid import HumanoidSession
from orbit_ros.nao import house
from orbit_ros.nao.screenshot import capture_supervisor

s = HumanoidSession(sim="webots", log_dir=False, memory=False)
nao = s.nao; sup = nao.sup
BLUE3 = next(i for i, it in enumerate(house.ITEMS) if it["label"] == "blue chocolate box"
             and abs(it["x"] - 3.63) < 0.01 and abs(it["y"] - 4.64) < 0.01)
NAME = f"blue_chocolate_box_{BLUE3}"


def boxes():
    nodes = nao._named_root_nodes()
    return {n: [round(v, 4) for v in nao._box_center(nodes[n])] + [round(nodes[n].getOrientation()[8], 3)]
            for n in nodes if "_chocolate_box_" in n}


def photo(name):
    try: capture_supervisor(sup, os.path.join(OUT, name + ".png"))
    except Exception as exc: print("photo failed", name, exc, flush=True)


R = {"box": NAME}
if a.part == "crash":
    from _box_setup import reset_boxes_to_home
    s.load_scene("living_room")
    R["setup_boxes_reset_to_home"] = reset_boxes_to_home(s)
    R["boxes_before"] = boxes()
    state = {"carried": 0}

    def progress(info):
        if s._carry_state is None: return
        c = nao._box_center(nao._named_root_nodes()[NAME])
        if house.landing_surface(*c) != "floor": return
        state["carried"] += 1
        if state["carried"] >= 8:
            nao.step(10)
            R["box_at_exit"] = [round(v, 4) for v in c]
            R["robot_at_exit"] = list(nao.pose())
            R["hand_connector_locked_at_exit"] = bool(nao.hand_connector().isLocked())
            R["boxes_at_exit"] = boxes()
            photo("crash_box_in_hand")
            json.dump(R, open(os.path.join(OUT, "crash.json"), "w"), indent=1, default=str)
            print("ending the process with the box in the hand at", R["box_at_exit"], flush=True)
            sys.stdout.flush(); os._exit(0)
    s._task_progress_callback = progress
    r = s.robot_call("transfer_chocolate_box", {"colour": "blue", "from_table": 3, "to_table": 4, "experimental": True})
    R["transfer_finished_before_exit"] = {"status": r["status"], "message": r.get("message")}   # the exit did not happen
    R["boxes_end"] = boxes()
    json.dump(R, open(os.path.join(OUT, "crash.json"), "w"), indent=1, default=str)
    print("the transfer ended before the exit point:", r["status"], r.get("message"), flush=True)
    os._exit(2)

else:                                                                  # recover: a new process, only load_scene
    crash = json.load(open(os.path.join(OUT, "crash.json")))
    before = boxes()
    R["box_before_load_scene"] = before[NAME]
    out = s.load_scene("living_room")
    after = boxes()
    R["load_scene"] = {k: v for k, v in out.items() if k not in ("rooms", "house_m")}
    R["box_after"] = after[NAME]
    others = {n: round(math.dist(crash["boxes_before"][n][:3], after[n][:3]), 4) for n in after if n != NAME
              and math.dist(crash["boxes_before"][n][:3], after[n][:3]) > 0.005}
    R["other_boxes_moved_from_setup_m"] = others
    c = after[NAME]
    support = house.box_support(*c[:3])
    R["box_support_after"] = support
    try: R["off_table_after"] = s._off_table_boxes()
    except ValueError as exc: R["off_table_after"] = [{"error": str(exc)}]
    photo("recover_after")
    R["checks"] = {
        "box_was_in_the_hand_over_the_floor_at_start": house.box_support(*R["box_before_load_scene"][:3]) is None
                                                       and house.landing_surface(*R["box_before_load_scene"][:3]) == "floor",
        "box_never_on_the_floor": support != "floor",
        "box_back_on_table_3": support == "table 3",
        "box_upright": c[3] >= 0.9,
        "no_other_box_moved": not others,
        "no_box_off_a_table": not R["off_table_after"],
        "hand_released": not bool(nao.hand_connector().isLocked()),
    }
    json.dump(R, open(os.path.join(OUT, "recover.json"), "w"), indent=1, default=str)
    print(json.dumps(R["checks"]), flush=True)
