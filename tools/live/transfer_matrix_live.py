"""Live transfer matrix through the product tools (transfer_chocolate_box / return_chocolate_box), with stage screenshots.

Setup resets every box to its world-file home ONCE before the run (teleport only in setup); inside and between transfers the
robot walks, grasps and places by itself. Each entry prints one JSON line; screenshots (before, during, after) go to
results_experiments/<experiment>/screenshots via ORBIT_EXPERIMENT_SHOTS.

    python tools/live/transfer_matrix_live.py '[["red",1,3],["red","return"], ...]' [experiment_id]
"""
import sys, os, math, json, time
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT)
os.environ.setdefault("ORBIT_EXPERIMENT_SHOTS", sys.argv[2] if len(sys.argv) > 2 else time.strftime("matrix_%Y%m%dT%H%M%SZ", time.gmtime()))
from orbit_ros.nao.humanoid import HumanoidSession
from orbit_ros.nao import house
s = HumanoidSession(sim="webots", log_dir=False)
_real_log = s._log
def _log(rec):                      # retries are printed, so a run shows when a fresh approach or grasp was needed
    if rec.get("event") in ("approach_retry", "grasp_retry"): print(json.dumps({"retry": rec}, default=str), flush=True)
    return _real_log(rec)
s._log = _log
sup = s.nao.sup; sup.simulationSetMode(sup.SIMULATION_MODE_FAST)
nodes = s.nao._named_root_nodes()
def reset_boxes():
    for i, it in enumerate(house.ITEMS):
        if it["label"].endswith("chocolate box"):
            n = nodes[f"{it['label'].replace(' ', '_')}_{i}"]
            n.getField("translation").setSFVec3f([it["x"], it["y"], it["z"]]); n.getField("rotation").setSFRotation([0, 0, 1, math.radians(it["rot"])]); n.resetPhysics()
    s.nao.step(10)
reset_boxes()                       # setup once: every box at its world-file home
_spec = sys.argv[1]           # a JSON list, or @file holding it (quotes survive no Windows process launcher)
if _spec.startswith("@"): _spec = open(_spec[1:], encoding="utf-8").read()
_entries = json.loads(_spec)
from orbit_ros import live_status
_exp = live_status.Experiment("transfer_" + os.environ["ORBIT_EXPERIMENT_SHOTS"], f"transfer matrix ({len(_entries)} steps)",
                              planned=len(_entries), out_dir=os.environ["ORBIT_EXPERIMENT_SHOTS"])
for entry in _entries:
    t0 = time.time()
    if entry[1] == "return":
        colour, a, b = entry[0], "?", "home"
        r = s.robot_call("return_chocolate_box", {"colour": colour, "experimental": True})
    else:
        colour, a, b = entry
        r = s.robot_call("transfer_chocolate_box", {"colour": colour, "from_table": a, "to_table": b, "experimental": True})
    d = r.get("data") or {}
    keep = {k: d[k] for k in ("placed_at", "placement_error_m", "box_center", "settle_trace", "lift_m", "hand_yaw_deg") if k in d}
    _exp.cycle(f"{colour} {a}->{b}", r["status"] == "ok", group="return" if entry[1] == "return" else "transfer",
               detail={"status": r["status"], "message": r.get("message"), "placement_error_m": d.get("placement_error_m")})
    print(json.dumps({"pair": [a, b], "colour": colour, "status": r["status"], "message": r.get("message"), "secs": round(time.time() - t0), **keep, **({"data": {k: v for k, v in d.items() if k not in keep}} if r["status"] != "ok" else {})}, default=str)[:1500], flush=True)
    print(json.dumps({"state_after": {"pose": s._pose(), "warning": r.get("warning"), "bumps": [(b.get("label"), b["x"], b["y"]) for b in s.bumps],
                      "sensed": [(o["label"], o["x"], o["y"]) for o in s.sonar_obs], "carrying": s._carry_state is not None,
                      "posture": getattr(s, "posture", None)}}, default=str), flush=True)
    if entry[1] == "return" or r["status"] == "ok":
        loc = s.robot_call("object_locations", {})
        print(json.dumps([{"o": b_["object"], "m": b_["measured"], "home": [b_["remembered"].get("home_table"), b_["remembered"].get("home_x"), b_["remembered"].get("home_y")], "ok": b_["memory_matches_simulation"]} for b_ in loc["data"]["boxes"] if b_["remembered"].get("moves") or (b_["measured"] or {}).get("held")], default=str), flush=True)
_exp.finish()
