"""Evaluate a detector on a split of the household dataset with one AP implementation for every model.

    python tools/vision/eval_detector.py --model coco|world|<weights.pt> [--split test] [--device cpu|0]
                                         [--src datasets/household_v1] [--out results_experiments/vision_eval_<stamp>.json]

  coco   : results_mcp/yolov8n.pt (COCO-80). Its names are mapped to dataset classes with COCO_MAP; only mapped classes
           are scored (a class COCO cannot name is reported as "not supported", never as 0 AP for this model).
  world  : YOLO-World (open vocabulary, yolov8s-worldv2.pt) prompted with WORLD_PROMPTS for every dataset class.
  *.pt   : a detector trained on this dataset (its names are the dataset classes).

Ground truth: the geometry labels of each image (raw/<id>.json, classes of data.yaml). Metrics per class: AP50
(all-point interpolated precision-recall area at IoU 0.5), AP50-95 (mean over IoU 0.50:0.05:0.95), precision and recall
at confidence >= 0.25; also recall by lighting state and by distance, and the mean inference time per image (after one
warm-up image) on the given device.
"""
import argparse, glob, json, math, os, statistics, sys, time
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT); os.chdir(ROOT)

COCO_MAP = {"bed": "bed", "couch": "sofa", "chair": "chair", "dining table": "dining table", "tv": "tv",
            "refrigerator": "refrigerator", "sink": "sink", "toilet": "toilet", "potted plant": "potted plant",
            "laptop": "laptop", "clock": "clock", "oven": "stove", "bowl": "bowl", "apple": "apple", "orange": "orange",
            "remote": "remote"}
WORLD_PROMPTS = {"tv": "television", "box table": "small low wooden table", "chocolate box": "small coloured box",
                 "rug": "rug", "charging station": "robot charging station", "kitchen counter": "kitchen counter",
                 "tv stand": "tv stand", "lamp": "floor lamp", "doorway": "open doorway", "door": "door",
                 "window": "window", "flowers": "flowers in a vase", "hot plate": "hot plate", "stove": "stove"}
CONF_OP = 0.25


def iou(a, b):
    ix = max(0.0, min(a[2], b[2]) - max(a[0], b[0])); iy = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    u = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / u if u > 0 else 0.0


def ap_at(preds, gts, thr):
    """preds: [(img, conf, box)], gts: {img: [box]} for one class -> (AP, precision@CONF_OP, recall@CONF_OP)."""
    n_gt = sum(len(v) for v in gts.values())
    if n_gt == 0: return None, None, None
    used = {k: [False] * len(v) for k, v in gts.items()}
    tps = []
    for img, conf, box in sorted(preds, key=lambda p: -p[1]):
        best, bj = 0.0, -1
        for j, g in enumerate(gts.get(img, [])):
            o = iou(box, g)
            if o > best: best, bj = o, j
        if best >= thr and not used[img][bj]:
            used[img][bj] = True; tps.append((conf, 1))
        else:
            tps.append((conf, 0))
    tp = fp = 0; prec, rec = [], []
    for _, t in tps:
        tp += t; fp += 1 - t; prec.append(tp / (tp + fp)); rec.append(tp / n_gt)
    ap, r_prev = 0.0, 0.0
    mono = prec[:]
    for i in range(len(mono) - 2, -1, -1): mono[i] = max(mono[i], mono[i + 1])
    for p, r in zip(mono, rec):
        ap += p * (r - r_prev); r_prev = r
    op = [t for c, t in tps if c >= CONF_OP]
    p_op = (sum(op) / len(op)) if op else 0.0
    r_op = sum(op) / n_gt
    return ap, p_op, r_op


def load_model(spec, classes, device):
    from ultralytics import YOLO
    if spec == "coco":
        m = YOLO(os.path.join(ROOT, "results_mcp", "yolov8n.pt"))
        names = {i: COCO_MAP.get(n) for i, n in m.names.items()}
    elif spec == "world":
        m = YOLO("yolov8s-worldv2.pt")
        prompts = [WORLD_PROMPTS.get(c, c) for c in classes]
        m.set_classes(prompts)
        names = {i: c for i, c in enumerate(classes)}
    else:
        m = YOLO(spec)
        names = {i: n for i, n in m.names.items()}
    return m, names


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", required=True); ap.add_argument("--split", default="test")
    ap.add_argument("--device", default="cpu"); ap.add_argument("--src", default=os.path.join("datasets", "household_v1"))
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    from ultralytics.utils import YAML        # the pinned Ultralytics 8.4.225 reads YAML itself; PyYAML is not installed
    data = YAML.load(os.path.join(a.src, "yolo", "data.yaml"))
    classes = [data["names"][i] for i in sorted(data["names"])]
    imgs = sorted(glob.glob(os.path.join(a.src, "yolo", "images", a.split, "*.png")))
    model, names = load_model(a.model, classes, a.device)
    supported = sorted({n for n in names.values() if n in classes})
    gts = {c: {} for c in classes}; meta = {}
    preds = {c: [] for c in classes}
    times = []
    for k, p in enumerate(imgs):
        sid = os.path.splitext(os.path.basename(p))[0]
        rec = json.load(open(os.path.join(a.src, "raw", sid + ".json")))
        meta[sid] = rec
        for l in rec["labels"]:
            if l["cls"] in gts: gts[l["cls"]].setdefault(sid, []).append(l["bbox_xyxy"])
        t0 = time.perf_counter()
        r = model.predict(source=p, device=a.device, verbose=False, conf=0.001, iou=0.6, max_det=100)[0]
        if k: times.append((time.perf_counter() - t0) * 1000)
        for b in r.boxes:
            c = names.get(int(b.cls.item()))
            if c in preds: preds[c].append((sid, float(b.conf.item()), [float(v) for v in b.xyxy[0].tolist()]))
    per = {}
    for c in classes:
        if c not in supported:
            per[c] = {"supported": False, "gt": sum(len(v) for v in gts[c].values())}; continue
        a50, p, rc = ap_at(preds[c], gts[c], 0.5)
        if a50 is None:
            per[c] = {"supported": True, "gt": 0}; continue
        a5095 = statistics.mean(ap_at(preds[c], gts[c], t)[0] for t in [0.5 + 0.05 * i for i in range(10)])
        by_light, by_dist = {}, {}
        for sid, boxes in gts[c].items():
            light = meta[sid]["light"]
            for g in boxes:
                hit = any(iou(b, g) >= 0.5 for s2, cf, b in preds[c] if s2 == sid and cf >= CONF_OP)
                L = by_light.setdefault(light, [0, 0]); L[0] += hit; L[1] += 1
                d = next((l["distance_m"] for l in meta[sid]["labels"] if l["cls"] == c and l["bbox_xyxy"] == g), None)
                key = "<1.5m" if d is not None and d < 1.5 else "1.5-3m" if d is not None and d < 3 else ">=3m"
                D = by_dist.setdefault(key, [0, 0]); D[0] += hit; D[1] += 1
        per[c] = {"supported": True, "gt": sum(len(v) for v in gts[c].values()), "AP50": round(a50, 4),
                  "AP50_95": round(a5095, 4), "precision": round(p, 4), "recall": round(rc, 4),
                  "recall_by_light": {k: f"{v[0]}/{v[1]}" for k, v in sorted(by_light.items())},
                  "recall_by_distance": {k: f"{v[0]}/{v[1]}" for k, v in sorted(by_dist.items())}}
    scored = [v for v in per.values() if v.get("AP50") is not None]
    summary = {"model": a.model, "split": a.split, "images": len(imgs), "device": a.device,
               "classes_scored": len(scored), "classes_not_supported": [c for c, v in per.items() if not v["supported"]],
               "mAP50_scored": round(statistics.mean(v["AP50"] for v in scored), 4) if scored else None,
               "mAP50_95_scored": round(statistics.mean(v["AP50_95"] for v in scored), 4) if scored else None,
               "inference_ms_mean": round(statistics.mean(times), 1) if times else None,
               "inference_ms_p95": round(sorted(times)[int(0.95 * (len(times) - 1))], 1) if times else None,
               "per_class": per}
    out = a.out or os.path.join("results_experiments", f"vision_eval_{os.path.basename(a.model).replace('.pt', '')}_"
                                f"{a.split}_{time.strftime('%Y%m%dT%H%M%SZ', time.gmtime())}.json")
    json.dump(summary, open(out, "w"), indent=1)
    print(json.dumps({k: v for k, v in summary.items() if k != "per_class"}, indent=1))
    for c, v in per.items():
        if v.get("AP50") is not None:
            print(f"  {c:18s} gt {v['gt']:4d}  AP50 {v['AP50']:.3f}  AP50-95 {v['AP50_95']:.3f}  P {v['precision']:.2f}  R {v['recall']:.2f}")
    print("OUT", out)


if __name__ == "__main__":
    main()
