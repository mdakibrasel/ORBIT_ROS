"""Live A/B check of fix log #86: YOLO recognition from the near spot vs from the viewing spot (go_to_object distance="view").

The 8 Dec run `yolo_live_20261208T033715Z` reached 8 of 8 items but YOLOv8n named only 2: from the spot go_to_object
uses (0.3-0.5 m from the item) the top camera saw only upholstery or one face. Here, for each item, in one session and
in this order:
  A  go_to_object {name}                     -> detect_objects   (the old near spot)
  B  go_to_object {name, distance: "view"}   -> detect_objects   (the new viewing spot)
Both through the MCP dispatch (HumanoidMcpServer.call_tool). The expected COCO label per item is fixed before the run and
a trial is a hit only if YOLO reports that label with its default 0.25 threshold (unchanged). The measured pose, the
distance and bearing to the item's centre, the camera frame and every detection are recorded for both. Nothing is moved
by the script.

    python tools/live/yolo_view_live.py
Writes results_experiments/yolo_view_<stamp>/ summary.json, rows.jsonl, <item>_near.png, <item>_view.png
"""
import json, math, os, sys, time
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT); os.chdir(ROOT)
from orbit_ros import live_status
from orbit_ros.nao import house
from orbit_ros.nao.humanoid import HumanoidSession
from orbit_ros.nao.mcp_server import HumanoidMcpServer

STAMP = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime())
OUT = os.path.join("results_experiments", f"yolo_view_{STAMP}")
TARGETS = [("sofa", "couch"), ("armchair", "chair"), ("television", "tv"), ("potted plant", "potted plant"),
           ("dining table", "dining table"), ("fridge", "refrigerator"), ("bed", "bed"), ("toilet", "toilet")]


def call(srv, name, args):
    r = srv.call_tool(name, args)
    p = r[0] if isinstance(r, tuple) else r
    return p if isinstance(p, dict) else {"status": "error", "message": str(p)}


def nearest_item(label, x, y):
    return min((i for i in house.ITEMS if i["label"] == label), key=lambda i: math.hypot(i["x"] - x, i["y"] - y))


def trial(s, srv, item, expected, mode):
    args = {"name": item} if mode == "near" else {"name": item, "distance": "view"}
    t0 = time.time()
    walk = call(srv, "go_to_object", args)
    row = {"item": item, "mode": mode, "expected_label": expected, "walk_status": walk.get("status"),
           "walk_message": str(walk.get("message"))[:240], "view": (walk.get("data") or {}).get("view")}
    if walk.get("status") == "ok":
        pose = s._pose()
        it = nearest_item(item, pose["x"], pose["y"])
        bearing = (math.degrees(math.atan2(it["y"] - pose["y"], it["x"] - pose["x"])) - pose["yaw_deg"] + 180) % 360 - 180
        png = s.nao.camera_png()
        if png:
            with open(os.path.join(OUT, f"{item.replace(' ', '_')}_{mode}.png"), "wb") as fh: fh.write(png)
        det = call(srv, "detect_objects", {})
        data = det.get("data") or {}
        dets = data.get("detections") or []
        row.update(measured_pose=pose, item_centre=[it["x"], it["y"]],
                   distance_to_centre_m=round(math.hypot(it["x"] - pose["x"], it["y"] - pose["y"]), 3),
                   bearing_to_item_deg=round(bearing, 1), detect_status=det.get("status"), detections=dets,
                   evidence_image=data.get("evidence_image"),
                   hit=any(d.get("label") == expected for d in dets),
                   best_expected_conf=max([d["confidence"] for d in dets if d.get("label") == expected], default=None))
    row["wall_s"] = round(time.time() - t0, 1)
    return row


def main():
    os.makedirs(OUT, exist_ok=True)
    s = HumanoidSession(sim="webots", log_dir=False)
    srv = HumanoidMcpServer(s, "yolo_view_live")
    s.load_scene("living_room")
    exp = live_status.Experiment(f"yolo_view_{STAMP}", "YOLO near vs view spot", planned=2 * len(TARGETS), out_dir=OUT,
                                 groups=("near", "view"))
    rows, falls = [], 0
    with open(os.path.join(OUT, "rows.jsonl"), "w", encoding="utf-8") as log:
        for item, expected in TARGETS:
            for mode in ("near", "view"):
                row = trial(s, srv, item, expected, mode)
                rows.append(row); log.write(json.dumps(row, default=str) + "\n"); log.flush()
                exp.cycle(f"{item} ({mode})", bool(row.get("hit")), group=mode,
                          detail={"walk": row["walk_status"], "best": row.get("best_expected_conf"),
                                  "labels": [d["label"] for d in row.get("detections", [])][:6]})
                print(json.dumps({k: row.get(k) for k in ("item", "mode", "walk_status", "distance_to_centre_m",
                                                          "bearing_to_item_deg", "hit", "best_expected_conf")}
                                 | {"labels": [(d["label"], d["confidence"]) for d in row.get("detections", [])]}), flush=True)
                if s._pose()["fallen"]:
                    falls += 1
                    break
            if falls: break
    def count(mode, key):
        return sum(1 for r in rows if r["mode"] == mode and r.get(key))
    summ = {"started_utc": STAMP, "items": len(TARGETS), "falls": falls,
            "near": {"reached": sum(1 for r in rows if r["mode"] == "near" and r["walk_status"] == "ok"), "hits": count("near", "hit")},
            "view": {"reached": sum(1 for r in rows if r["mode"] == "view" and r["walk_status"] == "ok"), "hits": count("view", "hit")},
            "rows": rows}
    json.dump(summ, open(os.path.join(OUT, "summary.json"), "w", encoding="utf-8"), indent=1, default=str)
    exp.finish(note=json.dumps({"near": summ["near"], "view": summ["view"], "falls": falls}))
    print("SUMMARY", json.dumps({k: summ[k] for k in ("near", "view", "falls")}), "OUT", OUT, flush=True)


if __name__ == "__main__":
    from orbit_mcp_server import _WebotsControllerLock
    lock = _WebotsControllerLock().acquire()
    try:
        main()
    finally:
        lock.release()
