"""Live multilingual commands in Webots: Hungarian, Chinese, French and Turkish instructions, executed end to end.

Each instruction goes to plan_and_execute (the real meta-tool planner, validator and executor; the LLM provider from
ORBIT_PROVIDER / .env). The check is the Supervisor pose, never the tool reply:
    room     the robot's room after the task equals the expected room (house.room_of on the Supervisor position)
    turn     the signed yaw change of a turn-only command is within 15 degrees of the requested angle
    upright  the robot is not fallen at the end
Every robot call is logged with its result. Success criteria are fixed here before the run; other outcomes are reported
as they are.

    python tools/live/multilingual_live.py
Writes results_experiments/multilingual_live_<stamp>/ summary.json and calls.jsonl.
"""
import json, os, sys, time
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT); os.chdir(ROOT)
try:
    from dotenv import load_dotenv; load_dotenv(os.path.join(ROOT, ".env"))
except ImportError:
    pass
from orbit_ros.nao.humanoid import HumanoidSession
from orbit_ros.nao.mcp_server import HumanoidMcpServer

# (language, instruction, English meaning, expected final room or None, expected signed yaw change or None)
CASES = [
    ("hu", "Menj a konyhába.", "Go to the kitchen.", "kitchen", None),
    ("zh", "去浴室，然后向右转40度。", "Go to the bathroom, then turn right 40 degrees.", "bathroom", None),
    ("fr", "Tourne à gauche de 60 degrés.", "Turn left 60 degrees.", None, 60.0),
    ("tr", "Yatak odasına git.", "Go to the bedroom.", "bedroom", None),
]
TURN_TOL_DEG = 15.0
STAMP = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime())
OUT = os.path.join("results_experiments", f"multilingual_live_{STAMP}")


def wrap(a):
    return (a + 180.0) % 360.0 - 180.0


def main():
    os.makedirs(OUT, exist_ok=True)
    calls = open(os.path.join(OUT, "calls.jsonl"), "w", encoding="utf-8")
    s = HumanoidSession(sim="webots")
    srv = HumanoidMcpServer(s, "multilingual_live")
    s.load_scene("living_room")
    real_call = s.robot_call
    current = {"case": None}

    def logged(name, args=None, *a, **k):
        t0 = time.time()
        r = real_call(name, args, *a, **k)
        calls.write(json.dumps({"case": current["case"], "tool": name, "args": args, "status": (r or {}).get("status"),
                                "message": (r or {}).get("message"), "wall_s": round(time.time() - t0, 1)},
                               ensure_ascii=False, default=str) + "\n"); calls.flush()
        print(f"CALL {name} {args} -> {(r or {}).get('status')}: {str((r or {}).get('message'))[:140]}", flush=True)
        return r

    s.robot_call = logged
    results = []
    for lang, text, meaning, room, turn in CASES:
        current["case"] = lang
        before = s._pose()
        t0 = time.time()
        res, is_err = srv._metatool("plan_and_execute", {"instruction": text})
        after = s._pose()
        checks = {"upright": not after["fallen"]}
        if room: checks["room"] = after["room"] == room
        if turn is not None:
            dyaw = wrap(after["yaw_deg"] - before["yaw_deg"])
            checks["turn"] = abs(dyaw - turn) <= TURN_TOL_DEG
        row = {"lang": lang, "instruction": text, "meaning": meaning, "expected_room": room, "expected_turn_deg": turn,
               "pose_before": before, "pose_after": after, "yaw_change_deg": round(wrap(after["yaw_deg"] - before["yaw_deg"]), 1),
               "tool_status": (res or {}).get("status"), "is_error": is_err, "checks": checks, "passed": all(checks.values()),
               "answer": str((res or {}).get("message") or (res or {}).get("result", {}).get("summary", ""))[:600],
               "wall_s": round(time.time() - t0, 1)}
        results.append(row)
        print("CASE", json.dumps({k: row[k] for k in ("lang", "passed", "checks", "yaw_change_deg", "wall_s")}, ensure_ascii=False), flush=True)
        print("  pose", before, "->", after, flush=True)
        if after["fallen"]:
            print("robot fallen: stopping the remaining cases", flush=True)
            break
    summary = {"started_utc": STAMP, "provider": os.getenv("ORBIT_PROVIDER", "groq"), "turn_tol_deg": TURN_TOL_DEG,
               "cases": results, "passed": sum(r["passed"] for r in results), "total": len(CASES)}
    json.dump(summary, open(os.path.join(OUT, "summary.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1, default=str)
    calls.close()
    print("SUMMARY", json.dumps({k: summary[k] for k in ("provider", "passed", "total")}), "->", OUT, flush=True)


if __name__ == "__main__":
    if len(sys.argv) > 1:   # any argument (e.g. --help): print usage, never start a controller by accident
        print(__doc__)
        sys.exit(0 if sys.argv[1] in ("-h", "--help") else 2)
    main()
