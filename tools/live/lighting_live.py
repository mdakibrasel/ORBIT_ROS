"""Live before/after evidence for the house lighting, room by room.

  --lighting previous   the lighting as it was before 2026-12-04, restored in the running world through the Supervisor: the
                        sky light ("sun") casting shadows, ambient occlusion radius 1 m, the earlier fill lights (bedroom and
                        bathroom: one each, off to one side)
  --lighting current    the world file as it is now

Per room, two pictures (unedited Supervisor.exportImage):
  - a perspective view across the room from a corner (2.1 m high, 35 degrees down), for the eye;
  - a straight-down view from 5 m above the room centre (the house has no ceiling), used for the numbers. Every pixel of the
    straight-down view is projected onto the floor; a pixel counts as floor when its floor point lies inside the room (5 cm
    in from the wall faces), outside every piece of furniture's footprint and outside the footprint of its top as seen from
    the camera (tall furniture leans outward in the picture), away from the robot, and outside the on-screen labels and
    device windows. On those floor pixels:
        uniformity  = 10th-percentile luminance / median luminance (1 = even; shadows and dark patches pull it down)
        dark_share  = share of floor pixels darker than 60 % of the median
        cv          = standard deviation / mean
    Floor textures (parquet planks, tiles) vary by themselves, equally in both phases.

    python tools/live/lighting_live.py --lighting previous|current

Writes results_experiments/lighting_<lighting>_<stamp>/{summary.json, *.png}.
"""
import argparse, json, math, os, sys, time
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT)

PITCH_DEG, HEIGHT, TOP_Z, FOV = 35.0, 2.1, 5.0, 1.0
PREVIOUS_FILLS = {4: ((7.0, 1.0), 1.0), 5: ((8.0, 7.3), 0.8), 6: (None, 0.0), 7: (None, 0.0)}


def rot_matrix(yaw_deg, pitch_deg):
    y, p = math.radians(yaw_deg), math.radians(pitch_deg)
    cy, sy, cp, sp = math.cos(y), math.sin(y), math.cos(p), math.sin(p)
    return [[cy * cp, -sy, cy * sp], [sy * cp, cy, sy * sp], [-sp, 0.0, cp]]


def axis_angle(R):
    ang = math.acos(max(-1.0, min(1.0, (R[0][0] + R[1][1] + R[2][2] - 1) / 2)))
    if abs(ang) < 1e-9: return [0.0, 0.0, 1.0, 0.0]
    ax = [(R[2][1] - R[1][2]), (R[0][2] - R[2][0]), (R[1][0] - R[0][1])]
    n = math.sqrt(sum(a * a for a in ax)) or 1.0
    return [ax[0] / n, ax[1] / n, ax[2] / n, ang]


def floor_point(R, cam, u, v, w, h, fov):
    """Floor (z = 0) point seen at pixel (u, v) by a Webots camera (+x forward, +y left, +z up) with rotation R."""
    f = (w / 2) / math.tan(fov / 2)
    d_cam = (1.0, -(u - w / 2) / f, -(v - h / 2) / f)
    d = [sum(R[i][k] * d_cam[k] for k in range(3)) for i in range(3)]
    if d[2] >= -1e-6: return None
    t = -cam[2] / d[2]
    return cam[0] + t * d[0], cam[1] + t * d[1]


def floor_mask_stats(path, R, cam, room_rect, items, robot_xy, step=3):
    from PIL import Image
    img = Image.open(path).convert("L"); w, h = img.size; px = img.load()
    x0, y0, x1, y1 = room_rect; inset = 0.06 + 0.05
    boxes = []
    for it in items:                                   # base footprint and the top's footprint as seen from the camera
        hx, hy = it["sx"] / 2 + 0.03, it["sy"] / 2 + 0.03
        top = it.get("sz", 0.0) or 0.0
        k = top / max(0.1, cam[2] - top)
        ox, oy = (it["x"] - cam[0]) * k, (it["y"] - cam[1]) * k
        boxes.append((min(it["x"] - hx, it["x"] - hx + ox), max(it["x"] + hx, it["x"] + hx + ox),
                      min(it["y"] - hy, it["y"] - hy + oy), max(it["y"] + hy, it["y"] + hy + oy)))
    vals = []
    for v in range(0, h, step):
        for u in range(0, w, step):
            if u > 0.84 * w or (u < 0.45 * w and v < 0.17 * h): continue        # device windows, labels and HUD text
            p = floor_point(R, cam, u, v, w, h, FOV)
            if p is None: continue
            x, y = p
            if not (x0 + inset <= x <= x1 - inset and y0 + inset <= y <= y1 - inset): continue
            if robot_xy and math.hypot(x - robot_xy[0], y - robot_xy[1]) < 0.45: continue
            if any(a <= x <= b and c <= y <= d for a, b, c, d in boxes): continue
            vals.append(px[u, v])
    vals.sort(); n = len(vals)
    if n < 100: return {"floor_pixels": n}
    med = vals[n // 2]; mean = sum(vals) / n
    sd = math.sqrt(sum((x - mean) ** 2 for x in vals) / n)
    return {"floor_pixels": n, "median": med, "uniformity": round(vals[n // 10] / med, 3),
            "dark_share": round(sum(x < 0.6 * med for x in vals) / n, 4), "cv": round(sd / mean, 3)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--lighting", choices=("previous", "current"), required=True)
    a = ap.parse_args()
    stamp = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime())
    out = os.path.join(ROOT, "results_experiments", f"lighting_{a.lighting}_{stamp}")
    os.makedirs(out, exist_ok=True)
    from orbit_ros.nao.humanoid import HumanoidSession
    from orbit_ros.nao import house
    from orbit_ros.nao.screenshot import capture_supervisor
    s = HumanoidSession(sim="webots", log_dir=False)
    s.load_scene("living_room")
    sup = s.nao.sup
    if s._vp is not None: s._vp.hold()
    node = sup.getFromDef("ORBIT_VIEW")
    pos_f, rot_f, fov_f = node.getField("position"), node.getField("orientation"), node.getField("fieldOfView")
    fov_f.setSFFloat(FOV)
    root = sup.getRoot().getField("children")
    sky = next(root.getMFNode(i) for i in range(root.getCount()) if root.getMFNode(i).getTypeName() == "TexturedBackgroundLight")
    if a.lighting == "previous":
        sky.getField("castShadows").setSFBool(True)
        node.getField("ambientOcclusionRadius").setSFFloat(1.0)
        for k, (xy, inten) in PREVIOUS_FILLS.items():
            light = sup.getFromDef(f"FILL_LIGHT_{k}")
            if light is None: continue
            if xy: light.getField("location").setSFVec3f([xy[0], xy[1], house.WALL_H - 0.25])
            light.getField("intensity").setSFFloat(inten)
    config = {"sky_light_casts_shadows": sky.getField("castShadows").getSFBool(),
              "ambient_occlusion_radius": node.getField("ambientOcclusionRadius").getSFFloat(),
              "fill_lights": [[round(v, 2) for v in sup.getFromDef(f"FILL_LIGHT_{k}").getField("location").getSFVec3f()[:2]]
                              + [sup.getFromDef(f"FILL_LIGHT_{k}").getField("intensity").getSFFloat()]
                              for k in range(8) if sup.getFromDef(f"FILL_LIGHT_{k}") is not None]}
    items = [it for it in house.ITEMS if it["obstacle"] or it.get("sz", 0) > 0.05 and it["label"] != "carpet"]
    rp = s.nao.node.getPosition(); robot_xy = (rp[0], rp[1])
    rows = {}
    for room, (_, rect, _) in house.ROOMS.items():
        x0, y0, x1, y1 = rect; cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
        vx, vy = x0 + 0.25, y0 + 0.25
        R = rot_matrix(math.degrees(math.atan2(cy - vy, cx - vx)), PITCH_DEG)
        pos_f.setSFVec3f([vx, vy, HEIGHT]); rot_f.setSFRotation(axis_angle(R)); s.nao.step(15)
        capture_supervisor(sup, os.path.join(out, f"lighting_{a.lighting}_{room}_view.png"))
        R = rot_matrix(90.0, 89.99); cam = (cx, cy, TOP_Z)
        pos_f.setSFVec3f(list(cam)); rot_f.setSFRotation(axis_angle(R)); s.nao.step(15)
        top = os.path.join(out, f"lighting_{a.lighting}_{room}_top.png"); capture_supervisor(sup, top)
        rows[room] = floor_mask_stats(top, R, cam, rect, items, robot_xy)
        print(room, rows[room], flush=True)
    if s._vp is not None: s._vp.release()
    summary = {"lighting": a.lighting, "started_utc": stamp, "config": config, "rooms": rows,
               "mean_uniformity": round(sum(r["uniformity"] for r in rows.values()) / len(rows), 3),
               "mean_dark_share": round(sum(r["dark_share"] for r in rows.values()) / len(rows), 4),
               "mean_cv": round(sum(r["cv"] for r in rows.values()) / len(rows), 3)}
    with open(os.path.join(out, "summary.json"), "w", encoding="utf-8") as fh:
        json.dump(summary, fh, indent=1)
    print(json.dumps({k: summary[k] for k in ("mean_uniformity", "mean_dark_share", "mean_cv")}), "->", out, flush=True)


if __name__ == "__main__":
    main()
