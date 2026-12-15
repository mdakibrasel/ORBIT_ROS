"""Live A/B test of test_grasp: old closure (stop at first opposing contact) vs the squeeze after contact (fix log #77).

Runs test_grasp through the real MCP dispatch (HumanoidMcpServer.call_tool) on open living-room floor, alternating the
two settings trial by trial (A = WebotsNao.GRASP_TEST_SQUEEZE_RAD 0.0, the code before the fix; B = the new value), so
both see the same robot state drift. Every reply is kept, nothing is retried or filtered.

    python tools/live/grasp_ab_live.py [pairs]        (default 6 pairs = 12 calls)
Writes results_experiments/grasp_ab_<stamp>/ trace.jsonl and summary.json.
"""
import json, os, sys, time
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT); os.chdir(ROOT)
from orbit_ros.nao.humanoid import HumanoidSession, WebotsNao
from orbit_ros.nao.mcp_server import HumanoidMcpServer
from orbit_ros import live_status

STAMP = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime())
OUT = os.path.join("results_experiments", f"grasp_ab_{STAMP}")
NEW = WebotsNao.GRASP_TEST_SQUEEZE_RAD


def call(srv, name, args):
    r = srv.call_tool(name, args)
    p = r[0] if isinstance(r, tuple) else r
    return p if isinstance(p, dict) else {"status": "error", "message": str(p)}


def main():
    pairs = int(sys.argv[1]) if len(sys.argv) > 1 else 6
    os.makedirs(OUT, exist_ok=True)
    trace = open(os.path.join(OUT, "trace.jsonl"), "w", encoding="utf-8")
    s = HumanoidSession(sim="webots", log_dir=False)
    srv = HumanoidMcpServer(s, "grasp_ab")
    s.load_scene("living_room")
    walk = call(srv, "go_to", {"x": 2.6, "y": 2.9})
    trace.write(json.dumps({"setup": "go_to", "status": walk.get("status"), "message": walk.get("message")}) + "\n")
    counts = {"A_old": [0, 0], "B_squeeze": [0, 0]}
    exp = live_status.Experiment(f"grasp_ab_{STAMP}", f"test_grasp A/B ({pairs} pairs)", planned=2 * pairs, out_dir=OUT,
                                 groups=("A_old", "B_squeeze"))
    for i in range(pairs):
        for arm, value in (("A_old", 0.0), ("B_squeeze", NEW)) if i % 2 == 0 else (("B_squeeze", NEW), ("A_old", 0.0)):
            WebotsNao.GRASP_TEST_SQUEEZE_RAD = value
            t0 = time.time()
            r = call(srv, "test_grasp", {"experimental": True})
            d = r.get("data") or {}
            row = {"pair": i, "arm": arm, "squeeze_rad": value, "status": r.get("status"), "message": r.get("message"),
                   "lift_m": d.get("lift_m"), "finger_contacts": d.get("finger_contacts"), "wall_s": round(time.time() - t0, 1),
                   "pose": s._pose()}
            trace.write(json.dumps(row, default=str) + "\n"); trace.flush()
            counts[arm][1] += 1; counts[arm][0] += r.get("status") == "ok"
            exp.cycle(f"pair {i} {arm}", r.get("status") == "ok", group=arm,
                      detail={"status": r.get("status"), "lift_m": d.get("lift_m"), "message": r.get("message")})
            print(json.dumps({k: row[k] for k in ("pair", "arm", "status", "message", "lift_m")}, default=str), flush=True)
    WebotsNao.GRASP_TEST_SQUEEZE_RAD = NEW
    trace.close()
    summary = {"started_utc": STAMP, "new_squeeze_rad": NEW, "ok_of_n": counts}
    exp.finish(note=json.dumps(counts))
    json.dump(summary, open(os.path.join(OUT, "summary.json"), "w", encoding="utf-8"), indent=1)
    print("SUMMARY", json.dumps(summary), "OUT", OUT)


if __name__ == "__main__":
    from orbit_mcp_server import _WebotsControllerLock
    lock = _WebotsControllerLock().acquire()
    try:
        main()
    finally:
        lock.release()
