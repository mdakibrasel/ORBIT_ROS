"""Ground-truth object labels for a Webots camera image, computed from the house geometry (house.ITEMS, wall_pieces).

Used to build and evaluate the household object detector (tools/vision/). Given the camera's MEASURED pose (Supervisor:
position and row-major orientation, Webots camera frame x forward, y left, z up), its image size and horizontal field
of view, every pixel is ray-cast against the solid geometry of the house: each item's bounding box (house.ITEMS, axis
aligned except the 20-degree frying pan, which is treated by its axis-aligned footprint), the wall pieces and the
entrance door panel. The nearest hit owns the pixel, so an object hidden behind another gets only its visible pixels.
Windows (glass) and doorways (open gaps in the walls) do not block the view; they are labelled where the ray passes
through them before hitting anything nearer.

A label is the bounding box of an object's VISIBLE pixels, with the visible fraction of its unoccluded projection.
Limitations, stated rather than hidden: items are their bounding boxes (a chair's open space under the seat blocks the
view in this model; the box of a chair is still its true extent), the robot's own arms are not modelled, and the
rasterisation runs at 1/4 resolution (boxes are accurate to about 4 px).
"""
from __future__ import annotations

import math

from . import house

# Item label -> detector class. Items not listed are not labelled (they still block the view).
CLASS_OF = {
    "bed": "bed", "sofa": "sofa", "armchair": "armchair", "chair": "chair", "desk chair": "chair",
    "wardrobe": "wardrobe", "bookshelf": "bookshelf",
    "dining table": "dining table", "coffee table": "coffee table", "desk": "desk",
    "table 1": "box table", "table 2": "box table", "table 3": "box table", "table 4": "box table",
    "television": "tv", "TV stand": "tv stand", "fridge": "refrigerator", "washing machine": "washing machine",
    "stove": "stove", "hot plate": "hot plate", "sink": "sink", "bathroom sink": "sink", "washbasin": "sink",
    "toilet": "toilet", "bathtub": "bathtub", "floor lamp": "lamp", "potted plant": "potted plant",
    "painting": "painting", "laptop": "laptop", "clock": "clock", "kitchen counter": "kitchen counter",
    "home station backdrop": "charging station", "carpet": "rug",
    "plate": "plate", "fruit bowl": "bowl", "frying pan": "frying pan", "apple": "apple", "orange": "orange",
    "rubber duck": "rubber duck", "TV remote": "remote", "sunflowers": "flowers",
    "chocolate box": "chocolate box",
}
PORTAL_CLASSES = ("window", "doorway", "door")
# How an item blocks the view (its LABEL is always its full box): open frames block nothing, tables only through their top.
SEE_THROUGH = {"chair", "desk chair", "floor lamp", "sunflowers"}
TOP_ONLY = {"dining table", "coffee table", "desk", "table 1", "table 2", "table 3", "table 4"}
TABLE_TOP_M = 0.05
CLASSES = sorted(set(CLASS_OF.values()) | set(PORTAL_CLASSES))

# Interior doorways: the gaps between the wall segments of house.WALLS (open from the floor to the ceiling).
DOORWAY_HEIGHT = house.WALL_H


def _doorways():
    """[(x1, y1, x2, y2)] gaps between collinear wall segments."""
    out = []
    segs = house.WALLS
    for i, (ax1, ay1, ax2, ay2) in enumerate(segs):
        for bx1, by1, bx2, by2 in segs[i + 1:]:
            if ay1 == ay2 == by1 == by2:                                  # both horizontal on the same line
                a0, a1 = sorted((ax1, ax2)); b0, b1 = sorted((bx1, bx2))
                lo, hi = (a1, b0) if a1 < b0 else (b1, a0)
                if 0 < hi - lo <= 2.0 and not any(
                        s[1] == s[3] == ay1 and min(s[0], s[2]) < hi and max(s[0], s[2]) > lo for s in segs):
                    out.append((lo, ay1, hi, ay1))
            elif ax1 == ax2 == bx1 == bx2:                                # both vertical on the same line
                a0, a1 = sorted((ay1, ay2)); b0, b1 = sorted((by1, by2))
                lo, hi = (a1, b0) if a1 < b0 else (b1, a0)
                if 0 < hi - lo <= 2.0 and not any(
                        s[0] == s[2] == ax1 and min(s[1], s[3]) < hi and max(s[1], s[3]) > lo for s in segs):
                    out.append((ax1, lo, ax1, hi))
    return sorted(set(out))


def scene_solids():
    """(solids, portals). solids: dicts {id, cls, label, lo, hi} (world AABB) that block the view; portals: thin
    see-through boxes (windows, doorways) labelled where the view passes through them. The entrance door panel is solid."""
    solids, portals = [], []
    for k, it in enumerate(house.ITEMS):
        name = "chocolate box" if it["label"].endswith("chocolate box") else it["label"]
        if name == "home station deck":                                  # 4 mm floor deck: neither object nor occluder
            continue
        lo = (it["x"] - it["sx"] / 2, it["y"] - it["sy"] / 2, it["z"])
        hi = (it["x"] + it["sx"] / 2, it["y"] + it["sy"] / 2, it["z"] + it["sz"])
        occl = (None if it["label"] in SEE_THROUGH else
                ((lo[0], lo[1], hi[2] - TABLE_TOP_M), hi) if it["label"] in TOP_ONLY else (lo, hi))
        solids.append({"id": f"item:{k}", "cls": CLASS_OF.get(name), "label": it["label"], "lo": lo, "hi": hi, "occl": occl})
    t = house.WALL_T / 2
    for k, (kind, x1, y1, x2, y2, sill, hgt) in enumerate(house.wall_pieces()):
        horiz = y1 == y2
        def box(z0, z1, pad=t):
            if horiz: return (min(x1, x2), y1 - pad, z0), (max(x1, x2), y1 + pad, z1)
            return (x1 - pad, min(y1, y2), z0), (x1 + pad, max(y1, y2), z1)
        if kind == "wall":
            lo, hi = box(0.0, house.WALL_H); solids.append({"id": f"wall:{k}", "cls": None, "label": "wall", "lo": lo, "hi": hi, "occl": (lo, hi)})
        elif kind == "window":
            lo, hi = box(0.0, sill); solids.append({"id": f"wall:{k}:below", "cls": None, "label": "wall", "lo": lo, "hi": hi, "occl": (lo, hi)})
            lo, hi = box(sill + hgt, house.WALL_H); solids.append({"id": f"wall:{k}:above", "cls": None, "label": "wall", "lo": lo, "hi": hi, "occl": (lo, hi)})
            lo, hi = box(sill, sill + hgt, pad=t * 0.5)
            portals.append({"id": f"window:{k}", "cls": "window", "label": "window", "lo": lo, "hi": hi})
        elif kind == "door":
            lo, hi = box(0.0, hgt); solids.append({"id": f"door:{k}", "cls": "door", "label": "entrance door", "lo": lo, "hi": hi, "occl": (lo, hi)})
            lo, hi = box(hgt, house.WALL_H); solids.append({"id": f"wall:{k}:above", "cls": None, "label": "wall", "lo": lo, "hi": hi, "occl": (lo, hi)})
    for k, (x1, y1, x2, y2) in enumerate(_doorways()):
        horiz = y1 == y2
        lo = (min(x1, x2), y1 - t * 0.5, 0.0) if horiz else (x1 - t * 0.5, min(y1, y2), 0.0)
        hi = (max(x1, x2), y1 + t * 0.5, DOORWAY_HEIGHT) if horiz else (x1 + t * 0.5, max(y1, y2), DOORWAY_HEIGHT)
        portals.append({"id": f"doorway:{k}", "cls": "doorway", "label": "doorway", "lo": lo, "hi": hi})
    return solids, portals


def _rays(width, height, hfov, cam_pos, R, step):
    """World-frame unit ray directions for the pixel grid (every `step` px, at pixel centres) and their pixel coords."""
    import numpy as np
    f = (width / 2.0) / math.tan(hfov / 2.0)
    us = np.arange(step / 2.0, width, step); vs = np.arange(step / 2.0, height, step)
    U, V = np.meshgrid(us, vs)
    cam = np.stack([np.ones_like(U), -(U - width / 2.0) / f, -(V - height / 2.0) / f], axis=-1)   # camera frame
    Rm = np.asarray(R, dtype=float).reshape(3, 3)
    d = cam @ Rm.T
    d /= np.linalg.norm(d, axis=-1, keepdims=True)
    return d, U, V


def _slab(o, d, lo, hi):
    """Entry distance of rays (origin o, directions d[..., 3]) into the AABB lo-hi; inf where missed."""
    import numpy as np
    with np.errstate(divide="ignore", invalid="ignore"):
        inv = 1.0 / d
        t1 = (np.asarray(lo) - o) * inv
        t2 = (np.asarray(hi) - o) * inv
    tmin = np.nanmax(np.minimum(t1, t2), axis=-1)
    tmax = np.nanmin(np.maximum(t1, t2), axis=-1)
    hit = (tmax >= np.maximum(tmin, 0.0)) & np.isfinite(tmin)
    t = np.where(tmin > 0.0, tmin, tmax)              # camera inside a box: the exit point
    return np.where(hit, t, np.inf)


def label_view(cam_pos, R, width, height, hfov, step=4, min_pixels=150, max_range=12.0):
    """Labels for one camera image: [{cls, id, label, bbox_xyxy, visible_px, visible_fraction, distance_m}] sorted by
    class; plus the per-pixel owner grid is not returned (only the boxes). Objects with fewer than `min_pixels` visible
    (full-resolution) pixels are left out."""
    import numpy as np
    solids, portals = scene_solids()
    d, U, V = _rays(width, height, hfov, cam_pos, R, step)
    o = np.asarray(cam_pos, dtype=float)
    occluders = [s["occl"] for s in solids if s.get("occl") is not None]
    t_near = np.min(np.stack([_slab(o, d, lo, hi) for lo, hi in occluders], axis=0), axis=0)   # nearest blocking surface
    t_near = np.where(t_near <= max_range, t_near, np.inf)
    px_area = step * step
    out = []

    def add(obj, own, unocc):
        n = int(own.sum())
        if n * px_area < min_pixels or obj["cls"] is None:
            return
        u, v = U[own], V[own]
        half = step / 2.0
        box = [max(0.0, float(u.min()) - half), max(0.0, float(v.min()) - half),
               min(float(width), float(u.max()) + half), min(float(height), float(v.max()) + half)]
        centre = [(a + b) / 2.0 for a, b in zip(obj["lo"], obj["hi"])]
        out.append({"cls": obj["cls"], "id": obj["id"], "label": obj["label"], "bbox_xyxy": [round(x, 1) for x in box],
                    "visible_px": n * px_area, "visible_fraction": round(n / max(1, int(unocc.sum())), 3),
                    "distance_m": round(math.dist(cam_pos, centre), 2), "centre_world": [round(c, 3) for c in centre]})

    eps = 1e-3
    for s in solids:
        if s["cls"] is None: continue
        ti = _slab(o, d, s["lo"], s["hi"])
        ti = np.where(ti <= max_range, ti, np.inf)
        own = np.isfinite(ti) & (ti <= t_near + eps)         # nothing that blocks the view is in front of it
        add(s, own, np.isfinite(ti))
    for p in portals:
        tp = _slab(o, d, p["lo"], p["hi"])
        own = np.isfinite(tp) & (tp <= t_near + house.WALL_T)                  # nothing solid in front of the opening
        add(p, own, np.isfinite(tp))
    return sorted(out, key=lambda r: (r["cls"], r["id"]))


def to_yolo(labels, width, height, class_index):
    """YOLO txt lines (class cx cy w h, normalised) for the labels whose class is in class_index."""
    lines = []
    for l in labels:
        if l["cls"] not in class_index: continue
        x0, y0, x1, y1 = l["bbox_xyxy"]
        if x1 - x0 < 2 or y1 - y0 < 2: continue
        lines.append(f"{class_index[l['cls']]} {(x0 + x1) / 2 / width:.6f} {(y0 + y1) / 2 / height:.6f} "
                     f"{(x1 - x0) / width:.6f} {(y1 - y0) / height:.6f}")
    return lines
