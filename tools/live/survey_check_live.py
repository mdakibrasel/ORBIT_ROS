"""Live: camera survey of all four tables (MCP survey_boxes) compared slot by slot with the Supervisor-measured boxes.

No box is moved or reset: the survey looks at the layout as it is (e.g. after a box_routes run). Fix log #93 check.
    python tools/live/survey_check_live.py
Writes results_experiments/survey_check_<stamp>/ summary.json, survey.json
"""
import json, os, sys, time
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT); os.chdir(ROOT)
from orbit_ros.nao.humanoid import HumanoidSession
from orbit_ros.nao.mcp_server import HumanoidMcpServer
from tools.live.box_routes_live import call, measure, compare_survey

STAMP = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime())
OUT = os.path.join("results_experiments", f"survey_check_{STAMP}")


def main():
    os.makedirs(OUT, exist_ok=True)
    s = HumanoidSession(sim="webots", log_dir=False)
    srv = HumanoidMcpServer(s, "survey_check_live")
    r = s.load_scene("living_room")
    m = measure(s)
    sv = call(srv, "survey_boxes", {})
    cmp = compare_survey(sv, m)
    json.dump({"load_scene_released": r.get("released_box_from_earlier_process"), "survey": sv, "comparison": cmp,
               "supervisor": m}, open(os.path.join(OUT, "survey.json"), "w", encoding="utf-8"), indent=1, default=str)
    stands = [{"table": t["table"]} for t in (sv.get("data") or {}).get("tables", [])]
    summary = {"started_utc": STAMP, **{k: v for k, v in cmp.items() if k != "rows"},
               "not_correct": [x for x in cmp["rows"] if x["result"] != "correct"], "survey_status": sv.get("status"),
               "survey_message": sv.get("message"), "tables": stands}
    json.dump(summary, open(os.path.join(OUT, "summary.json"), "w", encoding="utf-8"), indent=1, default=str)
    print("SUMMARY", json.dumps(summary, default=str), "OUT", OUT, flush=True)


if __name__ == "__main__":
    from orbit_mcp_server import _WebotsControllerLock
    lock = _WebotsControllerLock().acquire()
    try:
        main()
    finally:
        lock.release()
