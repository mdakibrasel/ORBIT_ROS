"""Live navigation tour of all rooms: go_to_room for every room in turn (twice round by default), then go_to_station.

Every leg goes through the MCP dispatch (HumanoidMcpServer.call_tool). A leg passes only when the tool returns ok AND the
Supervisor-measured pose afterwards is upright and inside the requested room (house.room_of); the station leg passes when
the tool returns ok and the robot is upright. Each leg is reported as an experiment cycle (dashboard), and the run's maps
(planned route vs measured path) are drawn automatically when the process ends (orbit_ros/auto_evidence.py).

    python tools/live/rooms_tour_live.py [laps]
Writes results_experiments/rooms_tour_<stamp>/ legs.jsonl, summary.json
"""
import json, os, sys, time
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT); os.chdir(ROOT)
from orbit_ros import live_status
from orbit_ros.nao import house
from orbit_ros.nao.humanoid import HumanoidSession
from orbit_ros.nao.mcp_server import HumanoidMcpServer

STAMP = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime())
OUT = os.path.join("results_experiments", f"rooms_tour_{STAMP}")
ORDER = ("kitchen", "bathroom", "bedroom", "living_room")


def call(srv, name, args):
    r = srv.call_tool(name, args)
    p = r[0] if isinstance(r, tuple) else r
    return p if isinstance(p, dict) else {"status": "error", "message": str(p)}


def main():
    laps = int(sys.argv[1]) if len(sys.argv) > 1 else 2
    os.makedirs(OUT, exist_ok=True)
    legs = open(os.path.join(OUT, "legs.jsonl"), "w", encoding="utf-8")
    s = HumanoidSession(sim="webots", log_dir=False)
    srv = HumanoidMcpServer(s, "rooms_tour")
    s.load_scene("living_room")
    plan = [("go_to_room", {"room": r}, r) for _ in range(laps) for r in ORDER] + [("go_to_station", {}, None)]
    exp = live_status.Experiment(f"rooms_tour_{STAMP}", f"room tour ({laps} laps + station)", planned=len(plan), out_dir=OUT,
                                 groups=ORDER + ("station",))
    falls = 0
    for i, (tool, args, room) in enumerate(plan, 1):
        t0 = time.time()
        r = call(srv, tool, args)
        pose = s._pose()
        falls += bool(pose["fallen"])
        ok = r.get("status") == "ok" and not pose["fallen"] and (room is None or pose["room"] == room)
        row = {"leg": i, "tool": tool, "args": args, "status": r.get("status"), "message": r.get("message"),
               "measured_pose": pose, "in_requested_room": None if room is None else pose["room"] == room,
               "replans": s.replans, "wall_s": round(time.time() - t0, 1), "passed": ok}
        legs.write(json.dumps(row, default=str) + "\n"); legs.flush()
        exp.cycle(f"{tool} {room or 'station'}", ok, group=room or "station",
                  detail={"status": r.get("status"), "room_measured": pose["room"], "message": r.get("message")})
        print(json.dumps({k: row[k] for k in ("leg", "tool", "args", "status", "passed", "wall_s")}, default=str),
              json.dumps(pose), flush=True)
        if pose["fallen"]:
            break                                    # a fallen robot is not moved on; reported as is
    legs.close()
    d = exp.data
    summary = {"started_utc": STAMP, "laps": laps, "legs_planned": len(plan), "legs_done": d["done"], "passed": d["passed"],
               "failed": d["failed"], "falls": falls, "groups": d["groups"], "total_replans": s.replans}
    exp.finish(note=json.dumps({"falls": falls}))
    json.dump(summary, open(os.path.join(OUT, "summary.json"), "w", encoding="utf-8"), indent=1)
    print("SUMMARY", json.dumps(summary), "OUT", OUT, flush=True)


if __name__ == "__main__":
    from orbit_mcp_server import _WebotsControllerLock
    lock = _WebotsControllerLock().acquire()
    try:
        main()
    finally:
        lock.release()
