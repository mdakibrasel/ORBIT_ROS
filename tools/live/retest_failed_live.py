"""Live re-test of the tools that failed in a previous full sweep (results_live/allcmds_*), in the sweep's own order and
with its own arguments, through the real MCP dispatch path (HumanoidMcpServer.call_tool) on the Webots NAO.

    python tools/live/retest_failed_live.py [experiment_id]

Writes results_live/retest_<stamp>/{trace.jsonl, results.json}; screenshots (ORBIT_EXPERIMENT_SHOTS) go to
results_experiments/<experiment_id>/screenshots. Setup only: load_scene between groups (no teleport inside a tool call).
"""
import json, os, sys, time
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT); sys.path.insert(0, os.path.join(ROOT, "tools", "live"))
import all_commands_live as sweep

STAMP = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime())
EXP = sys.argv[1] if len(sys.argv) > 1 else f"retest_{STAMP}"
OUT = os.path.join(ROOT, "results_live", f"retest_{STAMP}")

GROUPS = [   # (scene to start from, [(tool, args, note)])
    ("living_room", [("clean_direction", {"direction": "forward", "steps": 1, "mode": "vacuum"}, "brush no longer seen as an obstacle"),
                     ("clean_room", {"room": "kitchen", "pattern": "quick", "mode": "vacuum"}, ""),
                     ("clean_corners", {"room": "kitchen", "mode": "vacuum"}, ""),
                     ("plan_tasks", {"steps": [{"room": "bedroom"}, {"room": "kitchen"}]}, ""),
                     ("run_plan", {"steps": [{"room": "bedroom"}], "finish": "stay"}, ""),
                     ("return_to_start", {}, ""),
                     ("tour_house", {"finish": "stay"}, ""),
                     ("clean_house", {"pattern": "quick", "mode": "vacuum"}, ""),
                     ("execute_plan", {"plan": {"goal": "go to the kitchen", "feasible": True,
                                                "steps": [{"id": "s1", "tool": "go_to_room", "args": {"room": "kitchen"}}]}}, "")]),
    ("living_room", [("move_joints", {"targets": {"HeadYaw": 0.3}, "duration_s": 1.5, "experimental": True}, "head joints"),
                     ("move_joints", {"targets": {"HeadYaw": 0.0}, "duration_s": 1.5, "experimental": True}, "head back"),
                     ("test_grasp", {"experimental": True}, "shoulder relaxed first"),
                     ("go_to_table", {"table": 1}, ""),
                     ("choose_box_colour", {"colour": "red", "table": 1}, "head turns toward an out-of-view box"),
                     ("transfer_chocolate_box", {"colour": "red", "from_table": 1, "to_table": 3, "experimental": True}, ""),
                     ("return_chocolate_box", {"colour": "red", "experimental": True}, ""),
                     ("search_arxiv", {"query": "humanoid robot navigation", "limit": 3}, "retry on 429/timeout")]),
    ("living_room", [("lie_down", {"experimental": True}, ""),
                     ("stand_up", {}, "from the back: known open limitation")]),
]


def main():
    os.environ.setdefault("ORBIT_EXPERIMENT_SHOTS", EXP)
    os.makedirs(OUT, exist_ok=True)
    sweep._trace = open(os.path.join(OUT, "trace.jsonl"), "w", encoding="utf-8")
    from orbit_ros.nao.humanoid import HumanoidSession
    from orbit_ros.nao.mcp_server import HumanoidMcpServer
    s = HumanoidSession(sim="webots")
    srv = HumanoidMcpServer(s, "retest")
    t0 = time.time()
    for scene, calls in GROUPS:
        sweep.record("load_scene", "setup", {"scene": scene}, sweep.call(srv, "load_scene", {"scene": scene}), "group start")
        for tool, args, note in calls:
            t = time.time()
            sweep.record(tool, "valid", args, sweep.call(srv, tool, args), (note + f" [{time.time() - t:.0f} s]").strip())
    rows = [r for r in sweep.RESULTS if r["kind"] == "valid"]
    summary = {"experiment_id": EXP, "started_utc": STAMP, "wall_s": round(time.time() - t0, 1), "tested": len(rows),
               "ok": sum(1 for r in rows if not r["is_error"]), "results": sweep.RESULTS}
    with open(os.path.join(OUT, "results.json"), "w", encoding="utf-8") as fh:
        json.dump(summary, fh, indent=1, default=str)
    print(f"ok {summary['ok']}/{summary['tested']} in {summary['wall_s']} s -> {OUT}")


if __name__ == "__main__":
    main()
