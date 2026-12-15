"""Scene representation for camera detections: class, confidence, image box, 3D position, room, relationships, timestamp
and track id. Detection stays separate from action: nothing here moves the robot or marks an object as reached.

3D positions come only from geometry, never from a guess:
  * "map_association": the detection overlaps (IoU >= MIN_IOU) the projected outline of a mapped house object of a
    compatible class in the same camera view (scene_labels.label_view with the measured camera pose); the position is
    that object's mapped centre and the object id is kept.
  * "ray_cast": no mapped object matches; the ray through the bottom centre of the image box is intersected with the
    house geometry (nearest blocking surface, or the floor plane z = 0). The position is that hit point.
  * None: neither gives a point (the ray leaves the house within MAX_RANGE_M); the object has no 3D position.

Each observation carries "observed": True and "reached": False; an observation is evidence that the camera saw
something, not that the robot went there.
"""
import math

from . import house, scene_labels

MIN_IOU = 0.3
MAX_RANGE_M = 12.0
NEAR_M = 1.0
ON_TOP_GAP_M = 0.06            # an object counts as "on" another when its bottom is within this of the other's top
TRACK_GATE_M = 0.5             # same class within this distance of a track = the same object
DUPLICATE_IOU = 0.7            # same class, image boxes overlapping this much in one frame = one object
DUPLICATE_M = 0.3

# Detector label (COCO names of the stock model, or this project's own classes) -> scene class.
DETECTOR_TO_SCENE = {
    "dining table": {"dining table", "coffee table", "desk", "box table"},
    "couch": {"sofa", "armchair"}, "sofa": {"sofa"}, "armchair": {"armchair"},
    "chair": {"chair"}, "bed": {"bed"}, "tv": {"tv"}, "refrigerator": {"refrigerator"},
    "sink": {"sink"}, "toilet": {"toilet"}, "potted plant": {"potted plant"}, "laptop": {"laptop"},
    "clock": {"clock"}, "bowl": {"bowl"}, "apple": {"apple"}, "orange": {"orange"}, "remote": {"remote"},
    "oven": {"stove"}, "vase": {"flowers"}, "book": {"bookshelf"},
}


def scene_classes_for(label):
    """Scene classes a detector label may stand for (the label itself when it is already a scene class)."""
    return DETECTOR_TO_SCENE.get(label, set()) | ({label} if label in scene_labels.CLASSES else set())


def iou(a, b):
    x0, y0 = max(a[0], b[0]), max(a[1], b[1]); x1, y1 = min(a[2], b[2]), min(a[3], b[3])
    inter = max(0.0, x1 - x0) * max(0.0, y1 - y0)
    union = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / union if union > 0 else 0.0


def pixel_ray(u, v, width, height, hfov, R):
    """World-frame unit direction of the ray through pixel (u, v); same camera model as scene_labels._rays."""
    f = (width / 2.0) / math.tan(hfov / 2.0)
    c = (1.0, -(u - width / 2.0) / f, -(v - height / 2.0) / f)
    Rm = [R[0:3], R[3:6], R[6:9]]
    d = [sum(Rm[i][j] * c[j] for j in range(3)) for i in range(3)]
    n = math.sqrt(sum(x * x for x in d))
    return [x / n for x in d]


def ray_cast(cam_pos, d, max_range=MAX_RANGE_M):
    """(point, what) where the ray first meets a blocking surface of the house or the floor; (None, None) if nowhere."""
    import numpy as np
    solids, _ = scene_labels.scene_solids()
    o = np.asarray(cam_pos, dtype=float); dv = np.asarray(d, dtype=float)
    best, what = math.inf, None
    for s in solids:
        if s.get("occl") is None: continue
        t = float(scene_labels._slab(o, dv, *s["occl"]))
        if t < best: best, what = t, s["label"]
    if dv[2] < -1e-9:
        tf = -o[2] / dv[2]
        if tf < best: best, what = tf, "floor"
    if not math.isfinite(best) or best > max_range:
        return None, None
    return [round(float(x), 3) for x in o + best * dv], what


def _relationships(objs):
    """on / near / left_of between objects that have a 3D position (left_of seen from the camera: smaller image x)."""
    rel = []
    have = [o for o in objs if o.get("position_m")]
    for a in have:
        for b in have:
            if a is b: continue
            pa, pb = a["position_m"], b["position_m"]
            fa, fb = a.get("footprint"), b.get("footprint")
            if fb and fa and fb["lo"][0] <= pa[0] <= fb["hi"][0] and fb["lo"][1] <= pa[1] <= fb["hi"][1] \
                    and abs(fa["lo"][2] - fb["hi"][2]) <= ON_TOP_GAP_M:
                rel.append({"subject": a["track_id"], "relation": "on", "object": b["track_id"]})
            elif a["track_id"] < b["track_id"] and math.dist(pa[:2], pb[:2]) <= NEAR_M:
                rel.append({"subject": a["track_id"], "relation": "near", "object": b["track_id"],
                            "distance_m": round(math.dist(pa[:2], pb[:2]), 2)})
    xs = sorted(objs, key=lambda o: (o["bbox_xyxy"][0] + o["bbox_xyxy"][2]) / 2)
    for a, b in zip(xs, xs[1:]):
        rel.append({"subject": a["track_id"], "relation": "left_of", "object": b["track_id"], "frame": "camera"})
    return rel


def _suppress_duplicates(dets):
    """One detection per object: same label, boxes overlapping DUPLICATE_IOU -> keep the most confident."""
    keep = []
    for d in sorted(dets, key=lambda d: -d.get("confidence", 0.0)):
        if any(k["label"] == d["label"] and iou(k["bbox_xyxy"], d["bbox_xyxy"]) >= DUPLICATE_IOU for k in keep):
            continue
        keep.append(d)
    return keep


class SceneGraph:
    """Objects observed over time. update() takes one frame's detections with the camera pose it was taken from."""

    def __init__(self):
        self.tracks = {}          # track_id -> latest observation
        self._next = 1

    def _assign(self, obs):
        if obs.get("map_id"):
            for tid, t in self.tracks.items():
                if t.get("map_id") == obs["map_id"]: return tid
        if obs.get("position_m"):
            best, bt = TRACK_GATE_M, None
            for tid, t in self.tracks.items():
                if t["class"] == obs["class"] and t.get("position_m") and not (t.get("map_id") and obs.get("map_id")):
                    dist = math.dist(t["position_m"], obs["position_m"])
                    if dist <= best: best, bt = dist, tid
            if bt is not None: return bt
        tid = f"obj{self._next}"; self._next += 1
        return tid

    def update(self, detections, cam_pos, R, width, height, hfov, timestamp, expected=None):
        """detections: [{label, confidence, bbox_xyxy}]. expected: scene_labels.label_view output for this pose (computed
        when None). Returns the frame's observations (also stored as the latest state of their tracks)."""
        if expected is None:
            expected = scene_labels.label_view(cam_pos, R, width, height, hfov)
        used, frame = set(), []
        for d in _suppress_duplicates(detections):
            classes = scene_classes_for(d["label"])
            cands = [(iou(d["bbox_xyxy"], e["bbox_xyxy"]), e) for e in expected
                     if e["cls"] in classes and e["id"] not in used]
            score, match = max(cands, key=lambda c: c[0], default=(0.0, None))
            obs = {"class": d["label"], "confidence": d.get("confidence"), "bbox_xyxy": d["bbox_xyxy"],
                   "timestamp": timestamp, "observed": True, "reached": False}
            if match is not None and score >= MIN_IOU:
                used.add(match["id"])
                lo, hi = _bounds(match["id"])
                obs.update(class_scene=match["cls"], map_id=match["id"], map_label=match["label"],
                           position_m=match["centre_world"], position_source="map_association",
                           match_iou=round(score, 3), footprint={"lo": lo, "hi": hi})
            else:
                x0, y0, x1, y1 = d["bbox_xyxy"]
                p, what = ray_cast(cam_pos, pixel_ray((x0 + x1) / 2, y1 - 1, width, height, hfov, R))
                obs.update(class_scene=None, map_id=None, position_m=p,
                           position_source="ray_cast" if p else None, ray_hit=what)
            obs["room"] = house.room_of(*obs["position_m"][:2]) if obs.get("position_m") else None
            obs["track_id"] = self._assign(obs)
            frame = [f for f in frame if f["track_id"] != obs["track_id"]] + [obs]
            self.tracks[obs["track_id"]] = obs
        rel = _relationships(frame)
        return {"timestamp": timestamp, "objects": frame, "relationships": rel}

    def snapshot(self):
        objs = list(self.tracks.values())
        return {"objects": objs, "relationships": _relationships(objs)}


def _bounds(map_id):
    solids, portals = scene_labels.scene_solids()
    for s in solids + portals:
        if s["id"] == map_id: return list(s["lo"]), list(s["hi"])
    return None, None
