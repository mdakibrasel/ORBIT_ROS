"""Live test of plan repair: the world changes while a plan runs (fix log #76).

plan_and_execute (the real meta-tool executor and the real LLM provider from .env) gets "Move the red box from table
1 to table 3". Just before the plan's transfer step starts, the script moves the red box from table 1 to a free slot
on table 2, as if a person had moved it (scene perturbation, done once, never in product code). The planned step is
then invalid: the executor must notice (observation check or the step's own live precondition) and ask the provider
for a repaired plan, which is validated before it runs. Nothing else is changed.

The run is recorded as it happens: the executor trace events (plan, repair, root_cause, validate, drift_rejected,
observation_invalidates_plan), every robot tool call with its result, and where the red box ends up (Supervisor).
Success criteria (stated before the run): at least one repair event, the repaired plan validates, and the red box
ends on table 3 upright. Any other outcome is reported as it is.

    python tools/live/plan_repair_live.py
Writes results_experiments/plan_repair_<stamp>/ summary.json and calls.jsonl.
"""
import json, math, os, sys, time
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT); os.chdir(ROOT)
try:
    from dotenv import load_dotenv; load_dotenv(os.path.join(ROOT, ".env"))
except ImportError:
    pass
from orbit_ros.nao import house
from orbit_ros.nao.humanoid import HumanoidSession
from orbit_ros.nao.mcp_server import HumanoidMcpServer
from orbit_ros.nao.table_manipulation import free_table_spots

from orbit_ros.metatool.executor import Config
from orbit_ros.metatool.guard import Budget

# Execution time budget for this test only (fix log #144). The default 900 s is shorter than the median successful live
# transfer (14.4 min, n=28, events.jsonl 9-14 Dec). The repair this test needs adds one transfer-like step
# (recover_missing_boxes) before the transfer, so the budget is the default plus the longest successful live transfer
# (23.6 min = 1416 s). plan_repair9 stopped at 1369 s with "time budget exceeded" just before that transfer.
TIME_BUDGET_S = 900 + 1416

STAMP = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime())
OUT = os.path.join("results_experiments", f"plan_repair_{STAMP}")
INSTRUCTION = sys.argv[1] if len(sys.argv) > 1 else "Move the red box from table 1 to table 3."


def main():
    os.makedirs(OUT, exist_ok=True)
    calls = open(os.path.join(OUT, "calls.jsonl"), "w", encoding="utf-8")
    s = HumanoidSession(sim="webots")
    srv = HumanoidMcpServer(s, "plan_repair", metatool_config=Config(budget=Budget(seconds=TIME_BUDGET_S)))
    s.load_scene("living_room")
    nodes = s.nao._named_root_nodes()
    red = [r for r in s.nao.chocolate_box_records(nodes) if r["colour"] == "red"]
    box = red[0]["node"]
    summary = {"started_utc": STAMP, "instruction": INSTRUCTION, "red_boxes": len(red), "time_budget_s": TIME_BUDGET_S,
               "red_box_before": s._box_location(box)}
    moved = {"done": False}
    real_call = s.robot_call

    def wrapped(name, args=None, *a, **k):
        if name == "transfer_chocolate_box" and not moved["done"]:
            occupied = []
            t2, _ = s.nao.table_node(2, nodes)
            for r in s.nao.chocolate_box_records(nodes):
                c = s.nao._box_center(r["node"])
                size = house.box_world_size(t2)
                if abs(c[0] - t2["x"]) <= t2["sx"] / 2 and abs(c[1] - t2["y"]) <= t2["sy"] / 2:
                    occupied.append({"x": c[0], "y": c[1], "sx": size[0], "sy": size[1]})
            spot = free_table_spots(t2, occupied)[0]
            box.getField("translation").setSFVec3f([spot[0], spot[1], house.CHOCOLATE_BOX_CENTER_Z])
            box.resetPhysics(); s.nao.step(10)
            moved.update(done=True, to=[round(spot[0], 3), round(spot[1], 3)], before_call=name, call_args=args,
                         location_after_move=s._box_location(box))
            calls.write(json.dumps({"event": "perturbation", **moved}, default=str) + "\n"); calls.flush()
            print("PERTURBATION: red box moved to table 2", moved["to"], flush=True)
        t0 = time.time()
        r = real_call(name, args, *a, **k)
        calls.write(json.dumps({"event": "robot_call", "tool": name, "args": args, "status": (r or {}).get("status"),
                                "message": (r or {}).get("message"), "wall_s": round(time.time() - t0, 1)}, default=str) + "\n")
        calls.flush()
        print(f"CALL {name} {args} -> {(r or {}).get('status')}: {str((r or {}).get('message'))[:140]}", flush=True)
        return r

    s.robot_call = wrapped
    t0 = time.time()
    res, is_err = srv._metatool("plan_and_execute", {"instruction": INSTRUCTION})
    summary["wall_s"] = round(time.time() - t0, 1)
    summary["is_error"] = is_err
    summary["result"] = res
    summary["perturbation"] = moved
    summary["red_box_after"] = s._box_location(box)
    json.dump(summary, open(os.path.join(OUT, "summary.json"), "w", encoding="utf-8"), indent=1, default=str)
    calls.close()
    print(json.dumps({k: summary[k] for k in ("wall_s", "is_error", "red_box_after")}, default=str))
    print("RESULT", json.dumps(res, default=str)[:3000])
    print("OUT", OUT)


if __name__ == "__main__":
    from orbit_mcp_server import _WebotsControllerLock
    lock = _WebotsControllerLock().acquire()
    try:
        main()
    finally:
        lock.release()
