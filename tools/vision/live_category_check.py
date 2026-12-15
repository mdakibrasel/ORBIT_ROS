"""Live per-category check of the household detector through the robot's own MCP tools in Webots.

For one mapped item of every category (the first in house.ITEMS order, or the ones given): go_to_room(its room),
turn_to_object(it), detect_objects. The detections are compared with the geometry labels of the MEASURED camera pose that
detect_objects returns (orbit_ros/nao/scene_labels.py): the item counts as detected when a detection of a compatible class
overlaps its label with IoU >= 0.5. The robot walks and turns with the normal tools (guard, stop latch, call budget); no
Supervisor placement. Detection never triggers an action.

    set ORBIT_DETECTOR_MODEL=<weights>   (default: the stock COCO yolov8n)
    python tools/vision/live_category_check.py [label ...]
Writes results_experiments/vision_live_<stamp>/{checks.jsonl, summary.json}; the annotated frames are the
detect_objects evidence images listed per check.
"""
import json, os, sys, time
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT); os.chdir(ROOT)
from orbit_ros.nao import house, scene_graph, scene_labels
from orbit_ros.nao.humanoid import HumanoidSession
from orbit_ros.nao.mcp_server import HumanoidMcpServer

IOU_MIN = 0.5
STAMP = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime())
OUT = os.path.join("results_experiments", f"vision_live_{STAMP}")


def call(srv, name, args):
    r = srv.call_tool(name, args)
    p = r[0] if isinstance(r, tuple) else r
    return p if isinstance(p, dict) else {"status": "error", "message": str(p)}


def targets(wanted):
    seen, out = set(), []
    for it in house.ITEMS:
        name = "chocolate box" if it["label"].endswith("chocolate box") else it["label"]
        cls = scene_labels.CLASS_OF.get(name)
        if cls is None or house.room_of(it["x"], it["y"]) is None: continue
        if wanted and it["label"] not in wanted: continue
        if not wanted and cls in seen: continue
        seen.add(cls); out.append((cls, it))
    # openings are not house items: aim at the first mapped window, doorway and the entrance door with look_at_point
    solids, portals = scene_labels.scene_solids()
    for s in portals + [x for x in solids if x["cls"] == "door"]:
        if s["cls"] in seen or (wanted and s["label"] not in wanted): continue
        cx, cy = (s["lo"][0] + s["hi"][0]) / 2, (s["lo"][1] + s["hi"][1]) / 2
        room = next((house.room_of(cx + dx, cy + dy) for dx, dy in ((0.3, 0), (-0.3, 0), (0, 0.3), (0, -0.3))
                     if house.room_of(cx + dx, cy + dy)), None)
        if room is None: continue
        seen.add(s["cls"]); out.append((s["cls"], {"label": s["label"], "id": s["id"], "x": cx, "y": cy, "room": room}))
    return out


def main():
    wanted = sys.argv[1:]
    os.makedirs(OUT, exist_ok=True)
    s = HumanoidSession(sim="webots", log_dir=False)
    srv = HumanoidMcpServer(s, "vision-live")
    log = open(os.path.join(OUT, "checks.jsonl"), "w", encoding="utf-8")
    rows = []
    call(srv, "load_scene", {"room": "living_room"})
    for cls, it in targets(wanted):
        room = it.get("room") or house.room_of(it["x"], it["y"])
        t0 = time.time()
        g = call(srv, "go_to_room", {"room": room})
        t = (call(srv, "look_at_point", {"x": round(it["x"], 3), "y": round(it["y"], 3)}) if it.get("id")
             else call(srv, "turn_to_object", {"name": it["label"]}))
        d = call(srv, "detect_objects", {})
        data = d.get("data") or {}
        cp = data.get("camera_pose") or {}
        row = {"class": cls, "item": it["label"], "room": room, "go_to_room": g.get("status"), "turn_to_object": t.get("status"),
               "detect_status": d.get("status"), "model": data.get("model"), "evidence_image": data.get("evidence_image"),
               "wall_s": round(time.time() - t0, 1)}
        if d.get("status") == "ok" and cp.get("orientation"):
            labels = scene_labels.label_view(cp["position_m"], cp["orientation"], data["image_width"], data["image_height"],
                                             cp["hfov_rad"])
            target = [l for l in labels if l["cls"] == cls and (l["id"] == it["id"] if it.get("id") else l["label"] == it["label"])]
            dets = data.get("detections") or []
            best = max(((scene_graph.iou(x["bbox_xyxy"], l["bbox_xyxy"]), x) for l in target for x in dets
                        if cls in scene_graph.scene_classes_for(x["label"])), key=lambda p: p[0], default=(0.0, None))
            row.update(in_view=bool(target), visible_fraction=target[0]["visible_fraction"] if target else None,
                       label_bbox=target[0]["bbox_xyxy"] if target else None, best_iou=round(best[0], 3),
                       best_detection=best[1], detected=bool(target) and best[0] >= IOU_MIN,
                       detections=dets, scene_objects=len(((data.get("scene") or {}).get("objects")) or []))
        else:
            row.update(in_view=None, detected=False, error=d.get("message"))
        rows.append(row); log.write(json.dumps(row, default=str) + "\n"); log.flush()
        print(json.dumps({k: row.get(k) for k in ("class", "item", "in_view", "visible_fraction", "best_iou", "detected",
                                                    "go_to_room", "turn_to_object", "detect_status")}), flush=True)
    viewable = [r for r in rows if r.get("in_view")]
    summary = {"stamp": STAMP, "model": os.environ.get("ORBIT_DETECTOR_MODEL") or "yolov8n (COCO)", "iou_min": IOU_MIN,
               "checked": len(rows), "in_view": len(viewable), "detected": sum(r["detected"] for r in viewable),
               "per_class": {r["class"]: r["detected"] for r in rows},
               "not_in_view": [r["item"] for r in rows if not r.get("in_view")]}
    json.dump(summary, open(os.path.join(OUT, "summary.json"), "w", encoding="utf-8"), indent=1)
    print("SUMMARY", json.dumps(summary), flush=True)
    return 0


if __name__ == "__main__":
    from orbit_mcp_server import _WebotsControllerLock
    lock = _WebotsControllerLock().acquire()
    try:
        sys.exit(main())
    finally:
        lock.release()
