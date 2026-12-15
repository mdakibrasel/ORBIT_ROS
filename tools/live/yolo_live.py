"""Live test of YOLO object detection on the NAO's own camera (fix log #76).

detect_objects ran live in the 6 Dec sweep but returned 0 detections (the robot was looking at open floor). Here the
robot walks with the real go_to_object tool to house items that have a COCO class (YOLOv8n is trained on COCO) and
then calls detect_objects through the MCP dispatch; the camera image is saved next to the result. Expected label per
item is fixed before the run; a trial counts as a hit only if that label is detected (any confidence YOLO reports with
its default 0.25 threshold). Nothing is moved by the script.

    python tools/live/yolo_live.py
Writes results_experiments/yolo_live_<stamp>/ summary.json and one camera PNG per item.
"""
import base64, json, os, sys, time
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT); os.chdir(ROOT)
from orbit_ros.nao.humanoid import HumanoidSession
from orbit_ros.nao.mcp_server import HumanoidMcpServer

STAMP = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime())
OUT = os.path.join("results_experiments", f"yolo_live_{STAMP}")
TARGETS = [("sofa", "couch"), ("armchair", "chair"), ("television", "tv"), ("potted plant", "potted plant"),
           ("dining table", "dining table"), ("fridge", "refrigerator"), ("bed", "bed"), ("toilet", "toilet")]


def call(srv, name, args):
    r = srv.call_tool(name, args)
    p, err = (r[0], bool(r[1])) if isinstance(r, tuple) else (r, False)
    return p if isinstance(p, dict) else {"status": "error", "message": str(p)}, err


def main():
    os.makedirs(OUT, exist_ok=True)
    s = HumanoidSession(sim="webots", log_dir=False)
    srv = HumanoidMcpServer(s, "yolo_live")
    s.load_scene("living_room")
    rows = []
    for item, expected in TARGETS:
        walk, _ = call(srv, "go_to_object", {"name": item})
        row = {"item": item, "expected_label": expected, "walk_status": walk.get("status"), "walk_message": str(walk.get("message"))[:200]}
        if walk.get("status") == "ok":
            png = s.nao.camera_png()
            if png:
                with open(os.path.join(OUT, f"{item.replace(' ', '_')}.png"), "wb") as fh: fh.write(png)
            det, err = call(srv, "detect_objects", {})
            dets = ((det.get("data") or {}).get("detections") or [])
            row.update(detect_status=det.get("status"), detections=dets,
                       hit=any(d.get("label") == expected for d in dets),
                       best_expected_conf=max([d["confidence"] for d in dets if d.get("label") == expected], default=None))
            # 8 Dec second pass: go_to_object stops so close that the item fills the image (first run: the sofa view was
            # all upholstery). Three guarded backward steps, then the same detection again; both results are kept.
            back, _ = call(srv, "walk_backward", {"steps": 3})
            row["back_status"] = back.get("status")
            if back.get("status") == "ok":
                png = s.nao.camera_png()
                if png:
                    with open(os.path.join(OUT, f"{item.replace(' ', '_')}_back.png"), "wb") as fh: fh.write(png)
                det2, _ = call(srv, "detect_objects", {})
                dets2 = ((det2.get("data") or {}).get("detections") or [])
                row.update(detections_back=dets2, hit_back=any(d.get("label") == expected for d in dets2),
                           best_expected_conf_back=max([d["confidence"] for d in dets2 if d.get("label") == expected], default=None))
        rows.append(row)
        print(json.dumps({k: row.get(k) for k in ("item", "walk_status", "detect_status", "hit", "best_expected_conf", "back_status", "hit_back", "best_expected_conf_back")}
                         | {"labels": [(d["label"], d["confidence"]) for d in row.get("detections", [])]}), flush=True)
        json.dump({"started_utc": STAMP, "rows": rows}, open(os.path.join(OUT, "summary.json"), "w", encoding="utf-8"), indent=1)
    reached = [r for r in rows if r["walk_status"] == "ok"]
    summ = {"started_utc": STAMP, "items": len(rows), "reached": len(reached), "hits": sum(1 for r in reached if r.get("hit")),
             "hits_back": sum(1 for r in reached if r.get("hit_back")),
             "hits_either": sum(1 for r in reached if r.get("hit") or r.get("hit_back")),
            "rows": rows}
    json.dump(summ, open(os.path.join(OUT, "summary.json"), "w", encoding="utf-8"), indent=1)
    print("OUT", OUT, "reached", summ["reached"], "hits", summ["hits"], "hits_back", summ["hits_back"], "either", summ["hits_either"])


if __name__ == "__main__":
    from orbit_mcp_server import _WebotsControllerLock
    lock = _WebotsControllerLock().acquire()
    try:
        main()
    finally:
        lock.release()
