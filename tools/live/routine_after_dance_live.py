"""Live check: do tai_chi, sit_down, smooth_motion and test_grasp depend on what ran before them?

In the 7 Dec sweep tail, tai_chi and sit_down (balance guard, stance_settled false), smooth_motion turn_left_20
(RHipRoll 0.14 rad off target) and test_grasp (prop not held) failed right after `dance`. This script runs the same
calls through the real MCP dispatch path (HumanoidMcpServer.call_tool on a live HumanoidSession(sim="webots")) twice:

  A  rested   load_scene, walk to the bedroom (open floor, as in the sweep), then the five calls
  B  dance    load_scene, walk to the bedroom, dance, then immediately the same five calls

Before every call it records the measured leg joints (get_joint_positions). Nothing is retried or filtered; every
reply is written to results_experiments/routine_order_<stamp>/trace.jsonl and summary.json.

    python tools/live/routine_after_dance_live.py      (Webots house open; no other ORBIT controller running)
"""
import json, os, sys, time
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT); os.chdir(ROOT)
from orbit_ros.nao.humanoid import HumanoidSession
from orbit_ros.nao.mcp_server import HumanoidMcpServer

OUT = os.path.join("results_experiments", "routine_order_" + time.strftime("%Y%m%dT%H%M%SZ", time.gmtime()))
LEGS = ("LHipRoll", "RHipRoll", "LHipPitch", "RHipPitch", "LKneePitch", "RKneePitch", "LAnklePitch", "RAnklePitch",
        "LAnkleRoll", "RAnkleRoll")
CALLS = [("tai_chi", {}), ("sit_down", {}), ("stand_up", {}), ("smooth_motion", {"motion": "turn_left_20", "experimental": True}),
         ("test_grasp", {"experimental": True})]


def call(srv, name, args):
    try:
        r = srv.call_tool(name, args)
        p, err = (r[0], bool(r[1])) if isinstance(r, tuple) else (r, False)
        return {"ok_call": True, "is_error": err, "payload": p}
    except Exception as e:
        return {"ok_call": False, "is_error": True, "error": f"{type(e).__name__}: {e}"}


def legs(srv):
    p = call(srv, "get_joint_positions", {}).get("payload")
    d = p.get("data", p) if isinstance(p, dict) else {}
    if not isinstance(d, dict): return {}
    return {k: round(float(d[k]["position_rad"]), 3) for k in LEGS if isinstance(d.get(k), dict) and "position_rad" in d[k]}


def main():
    os.makedirs(OUT, exist_ok=True)
    trace = open(os.path.join(OUT, "trace.jsonl"), "w", encoding="utf-8")
    s = HumanoidSession(sim="webots")
    srv = HumanoidMcpServer(s, "routine_order")
    results = {}

    def rec(cond, name, args, res, leg):
        p = res.get("payload")
        try:
            feet = [round(f, 1) for f, _, _ in s.nao._foot_state()]
        except Exception:
            feet = None
        row = {"condition": cond, "command": name, "args": args, "call_ok": res.get("ok_call"), "is_error": res.get("is_error"),
               "status": p.get("status") if isinstance(p, dict) else None,
               "message": p.get("message") if isinstance(p, dict) else res.get("error"),
               "stance_settled": p.get("stance_settled") if isinstance(p, dict) else None, "legs_before": leg,
               "foot_forces_after_N": feet, "data": (p.get("data") if isinstance(p, dict) else None)}
        trace.write(json.dumps(row, default=str) + "\n"); trace.flush()
        results.setdefault(cond, []).append(row)
        print(f"[{cond}] {name:14} -> {row['status']}  {str(row['message'])[:110]}")

    cycles = int(os.environ.get("ROUTINE_CYCLES", "0"))       # 8 Dec: repeat condition B to measure a failure rate
    conds = ("A_rested", "B_after_dance") if not cycles else tuple(f"B_after_dance_{k + 1}" for k in range(cycles))
    for cond in conds:
        for name, args in (("load_scene", {"scene": "living_room"}), ("go_to_room", {"room": "bedroom"})):
            rec(cond, name, args, call(srv, name, args), None)
        if cond.startswith("B_after_dance"):
            rec(cond, "dance", {}, call(srv, "dance", {}), legs(srv))
        for name, args in CALLS:
            leg = legs(srv)
            rec(cond, name, args, call(srv, name, args), leg)
    trace.close()
    summ = {c: {r["command"]: r["status"] for r in rows if r["command"] in dict(CALLS)} for c, rows in results.items()}
    json.dump({"summary": summ, "rows": results}, open(os.path.join(OUT, "summary.json"), "w", encoding="utf-8"), indent=1, default=str)
    print(json.dumps(summ, indent=1)); print("OUT", OUT)


if __name__ == "__main__":
    from orbit_mcp_server import _WebotsControllerLock
    lock = _WebotsControllerLock().acquire()
    try:
        main()
    finally:
        lock.release()
