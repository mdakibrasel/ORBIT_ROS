"""Clean, high-resolution renders of the house for the thesis (Fig. 3.2 full house, Fig. 3.3 the four rooms).

One Supervisor.exportImage is limited to the size of the Webots 3D view (1314 x 627 px here) and, at a field of view
wide enough for the whole 10 x 8 m house, gives about 75 px per metre. Instead the plan view is TILED: the Viewpoint
looks straight down from TILE_Z = 150 m with a narrow field of view (nearly orthographic: a 2.5 m wall top shifts at most
about 4 cm at a tile edge), one tile per grid cell, and the tiles are pasted at their exact metre offsets (about 390
px/m). The four room plans are crops of that mosaic. Each room also gets one angled perspective view.

Clean means: every Supervisor text label of this project (HUD 0-5 / 20-25, task overlay 40-59) is blanked before the
first image. The device overlays (robot camera insets, display insets) are a Webots GUI setting stored in
webots/worlds/.orbit_house.wbproj (renderingDevicePerspectives, ";1;" = shown); they must be hidden there while Webots is
closed, before this script runs (the queue does it and keeps a backup). Nothing in the scene is moved except the
Viewpoint; the robot stands at its station (load_scene living_room). Images are unedited exports apart from the pasting.

    python tools/live/house_renders_live.py [--tag name]

Writes results_experiments/house_renders_<tag>_<stamp>/ tiles/*.png, house_plan.png, room_<name>_plan.png,
room_<name>_view.png, summary.json (tile poses read back from the Viewpoint, px per metre, robot pose).
"""
import argparse, json, math, os, sys, time
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT); sys.path.insert(0, os.path.join(ROOT, "tools", "live"))
from house_views_live import shoot

TILE_Z = 150.0
TILE_W_M = 3.6                 # ground width of one tile
HOUSE = (-0.3, -0.3, 10.3, 8.3)  # x0, y0, x1, y1 with a margin round the outer walls
LABEL_IDS = list(range(0, 6)) + list(range(20, 26)) + list(range(40, 60))

ROOM_VIEWS = {   # angled view into each room from above its outer corner: (x, y, z, yaw deg, pitch deg down, fov rad)
    "living_room": (-0.2, -0.2, 3.6, 38, 38, 1.2),
    "kitchen": (-0.2, 8.2, 3.6, -38, 38, 1.2),
    "bedroom": (10.2, -0.2, 3.6, 142, 38, 1.2),
    "bathroom": (10.2, 8.2, 3.6, -142, 38, 1.2),
}


def clear_labels(sup):
    for k in LABEL_IDS:
        sup.setLabel(k, "", 0.0, 0.0, 0.01, 0x000000, 1.0, "Arial")


def stop_overlay_labels(nao):
    """The robot backend rewrites the camera labels (ids 40, 41, 50, 51) every few steps, so blanking them once is not
    enough: the 10 Dec renders still showed them. Without overlay cameras registered it no longer writes them."""
    nao._overlay_cams = {}


TILE_NEAR = 100.0              # near clipping plane for the tiles; everything in the house is at least 140 m below the camera


def depth_step_m(z, near, bits=24):
    """Smallest height difference a `bits`-bit depth buffer separates at distance z (far plane at infinity)."""
    return z * z / (near * 2 ** bits)


def shoot_tiles(s, out, views):
    """shoot() with the near plane at TILE_NEAR, restored afterwards. With the world's near plane of 0.05 m the depth
    step at 150 m is 2.7 cm, so the rug and the 4 mm station deck disappeared into the floor (fix log #140)."""
    near = s.nao.sup.getFromDef("ORBIT_VIEW").getField("near")
    before = near.getSFFloat()
    near.setSFFloat(TILE_NEAR)
    try:
        return shoot(s, out, views)
    finally:
        near.setSFFloat(before)


def tile_grid(aspect):
    """Tile centres (x, y) covering HOUSE with tiles TILE_W_M wide and TILE_W_M / aspect high, 5 % overlap."""
    w, h = TILE_W_M, TILE_W_M / aspect
    x0, y0, x1, y1 = HOUSE
    nx, ny = math.ceil((x1 - x0) / (0.95 * w)), math.ceil((y1 - y0) / (0.95 * h))
    sx = (x1 - x0 - w) / max(1, nx - 1); sy = (y1 - y0 - h) / max(1, ny - 1)
    return [(x0 + w / 2 + i * sx, y0 + h / 2 + j * sy) for j in range(ny) for i in range(nx)], (w, h)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tag", default="thesis")
    a = ap.parse_args()
    from PIL import Image
    from orbit_ros.nao import house
    from orbit_ros.nao.humanoid import HumanoidSession
    stamp = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime())
    out = os.path.join(ROOT, "results_experiments", f"house_renders_{a.tag}_{stamp}")
    tiles_dir = os.path.join(out, "tiles"); os.makedirs(tiles_dir, exist_ok=True)
    s = HumanoidSession(sim="webots", log_dir=False)
    s.load_scene("living_room")
    sup = s.nao.sup
    stop_overlay_labels(s.nao)
    clear_labels(sup); s.nao.step(5)
    fov = 2 * math.atan(TILE_W_M / 2 / TILE_Z)
    # probe the 3D view's aspect with one tile, then lay out the grid
    probe = shoot_tiles(s, tiles_dir, {"probe": (5.0, 4.0, TILE_Z, 90, 90, fov)})
    W, H = Image.open(os.path.join(tiles_dir, probe["probe"]["file"])).size
    centres, (tw, th) = tile_grid(W / H)
    views = {f"tile_{k:02d}": (cx, cy, TILE_Z, 90, 90, fov) for k, (cx, cy) in enumerate(centres)}
    clear_labels(sup)
    done = shoot_tiles(s, tiles_dir, views)
    ppm = W / tw                                    # pixels per metre (horizontal field of view sets the width)
    x0, y0, x1, y1 = HOUSE
    plan = Image.new("RGB", (round((x1 - x0) * ppm), round((y1 - y0) * ppm)), "white")
    for name, (cx, cy, *_rest) in views.items():
        im = Image.open(os.path.join(tiles_dir, done[name]["file"])).convert("RGB")
        left = round((cx - tw / 2 - x0) * ppm); top = round((y1 - (cy + th / 2)) * ppm)   # +y is up in the image
        plan.paste(im, (left, top))
    plan.save(os.path.join(out, "house_plan.png"))
    rooms = {}
    for room, (_start, (rx0, ry0, rx1, ry1), _floor) in house.ROOMS.items():
        m = 0.12                                    # keep the surrounding walls in the crop
        box = (round((rx0 - m - x0) * ppm), round((y1 - (ry1 + m)) * ppm), round((rx1 + m - x0) * ppm), round((y1 - (ry0 - m)) * ppm))
        plan.crop(box).save(os.path.join(out, f"room_{room}_plan.png")); rooms[room] = {"plan": f"room_{room}_plan.png", "crop_px": box}
    clear_labels(sup)
    angled = shoot(s, out, {f"room_{k}_view": v for k, v in ROOM_VIEWS.items()})
    for room in rooms: rooms[room]["view"] = angled[f"room_{room}_view"]
    x, y, yaw, fallen = s.nao.pose()
    summary = {"tag": a.tag, "started_utc": stamp, "tile_z_m": TILE_Z, "tile_ground_m": [round(tw, 3), round(th, 3)],
               "tile_px": [W, H], "px_per_m": round(ppm, 1), "tiles": {k: {**done[k], "centre": [round(v, 3) for v in views[k][:2]]}
                                                                       for k in views},
               "all_tile_poses_verified": all(d["pose_verified"] for d in done.values()),
               "house_plan_px": list(plan.size), "rooms": rooms,
               "robot_pose": {"x": round(x, 3), "y": round(y, 3), "yaw_deg": round(yaw, 1), "fallen": fallen},
               "labels_cleared": LABEL_IDS}
    with open(os.path.join(out, "summary.json"), "w", encoding="utf-8") as fh:
        json.dump(summary, fh, indent=1)
    print(json.dumps({k: summary[k] for k in ("px_per_m", "house_plan_px", "all_tile_poses_verified")}), "->", out, flush=True)


if __name__ == "__main__":
    main()
