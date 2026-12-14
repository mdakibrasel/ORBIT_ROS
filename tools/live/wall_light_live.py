"""Live evidence for bright patches on the house walls, room by room, and which light source causes them.

For each room and each of its four walls, a camera (the 3D view) stands 0.4 m in front of the opposite wall, 1.2 m high,
and looks straight across at the wall (unedited Supervisor.exportImage). Every pixel is cast back into the scene; it counts
as wall when its ray reaches the inner face of a solid wall piece of that room (not a window opening, not a doorway) before
it hits any piece of furniture or the robot, between 0.1 m and 2.3 m high and 0.1 m away from the corners. On those pixels:

    median          median luminance (0-255)
    p99             99th percentile luminance
    saturated_share share of wall pixels with a colour channel >= 250 (burnt-out white)
    hot_share       share of wall pixels brighter than 1.3 x the wall's median after a 9 px blur (a bright patch, not
                    plaster texture)
    evenness        5th / 95th percentile of the blurred luminance (1 = evenly lit)

With --attribute the same views are repeated with one group of lights switched off at a time (sky light, ceiling lights,
fill lights, floor lamp; switched off through the Supervisor and restored afterwards), so the drop in hot and saturated
pixels shows which source makes them.

    python tools/live/wall_light_live.py --tag before|after [--attribute]

Writes results_experiments/walls_<tag>_<stamp>/{summary.json, *.png}.
"""
import argparse, json, math, os, sys, time
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT)

EYE_Z, BACK, FOV = 1.2, 0.4, 1.2
WALL_FACES = {0: "east", 90: "north", 180: "west", 270: "south"}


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


def ray_box(o, d, b):
    """Entry distance of ray o + t d into the axis-aligned box b = (x0, x1, y0, y1, z0, z1), or None."""
    t0, t1 = 0.0, 1e9
    for k in range(3):
        lo, hi = b[2 * k], b[2 * k + 1]
        if abs(d[k]) < 1e-12:
            if not lo <= o[k] <= hi: return None
            continue
        a, c = (lo - o[k]) / d[k], (hi - o[k]) / d[k]
        if a > c: a, c = c, a
        t0, t1 = max(t0, a), min(t1, c)
        if t0 > t1: return None
    return t0


def view_for(rect, yaw, wall_t):
    """Camera position looking at the wall that faces direction yaw, and the target wall's plane (axis, value, span)."""
    x0, y0, x1, y1 = rect; cx, cy = (x0 + x1) / 2, (y0 + y1) / 2; h = wall_t / 2
    if yaw == 0: return (x0 + h + BACK, cy), (0, x1 - h, (y0, y1))
    if yaw == 180: return (x1 - h - BACK, cy), (0, x0 + h, (y0, y1))
    if yaw == 90: return (cx, y0 + h + BACK), (1, y1 - h, (x0, x1))
    return (cx, y1 - h - BACK), (1, y0 + h, (x0, x1))


def wall_stats(path, R, cam, plane, solid_spans, boxes, wall_h, step=2):
    from PIL import Image, ImageFilter
    img = Image.open(path).convert("RGB"); w, h = img.size
    lum = img.convert("L"); blur = lum.filter(ImageFilter.BoxBlur(4))
    P, L, B = img.load(), lum.load(), blur.load()
    f = (w / 2) / math.tan(FOV / 2)
    axis, val, (lo, hi) = plane
    vals, bvals, sat = [], [], 0
    for v in range(0, h, step):
        for u in range(0, w, step):
            if u > 0.84 * w or (u < 0.45 * w and v < 0.17 * h): continue        # device windows, labels and HUD text
            dc = (1.0, -(u - w / 2) / f, -(v - h / 2) / f)
            d = [sum(R[i][k] * dc[k] for k in range(3)) for i in range(3)]
            if abs(d[axis]) < 1e-9: continue
            t = (val - cam[axis]) / d[axis]
            if t <= 0: continue
            p = [cam[k] + t * d[k] for k in range(3)]
            along = p[1 - axis]
            if not (lo + 0.1 <= along <= hi - 0.1 and 0.1 <= p[2] <= wall_h - 0.1): continue
            if not any(a <= along <= b for a, b in solid_spans): continue
            if any((tb := ray_box(cam, d, b)) is not None and tb < t - 0.02 for b in boxes): continue
            r, g, bl = P[u, v]
            vals.append(L[u, v]); bvals.append(B[u, v]); sat += max(r, g, bl) >= 250
    n = len(vals)
    if n < 200: return {"wall_pixels": n}
    vals.sort(); sb = sorted(bvals); med = vals[n // 2]
    return {"wall_pixels": n, "median": med, "p99": vals[int(n * 0.99)], "saturated_share": round(sat / n, 4),
            "hot_share": round(sum(x > 1.3 * sb[n // 2] for x in bvals) / n, 4),
            "evenness": round(sb[n // 20] / max(1, sb[int(n * 0.95)]), 3)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tag", required=True)
    ap.add_argument("--attribute", action="store_true")
    a = ap.parse_args()
    stamp = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime())
    out = os.path.join(ROOT, "results_experiments", f"walls_{a.tag}_{stamp}")
    os.makedirs(out, exist_ok=True)
    from orbit_ros.nao.humanoid import HumanoidSession
    from orbit_ros.nao import house
    from orbit_ros.nao.screenshot import capture_supervisor
    s = HumanoidSession(sim="webots", log_dir=False)
    s.load_scene("living_room")
    sup = s.nao.sup
    if s._vp is not None: s._vp.hold()
    node = sup.getFromDef("ORBIT_VIEW")
    pos_f, rot_f = node.getField("position"), node.getField("orientation")
    node.getField("fieldOfView").setSFFloat(FOV)
    root = sup.getRoot().getField("children")
    kids = [root.getMFNode(i) for i in range(root.getCount())]
    groups = {"sky_light": [(n.getField("luminosity"), n.getField("luminosity").getSFFloat()) for n in kids
                            if n.getTypeName() == "TexturedBackgroundLight"],
              "ceiling_lights": [(n.getField("pointLightIntensity"), n.getField("pointLightIntensity").getSFFloat())
                                 for n in kids if n.getTypeName() == "CeilingLight"],
              "fill_lights": [(n.getField("intensity"), n.getField("intensity").getSFFloat()) for n in kids
                              if n.getTypeName() == "PointLight"],
              "floor_lamp": [(n.getField("pointLightIntensity"), n.getField("pointLightIntensity").getSFFloat())
                             for n in kids if n.getTypeName() == "FloorLight"]}
    config = {g: [round(v, 2) for _, v in fs] for g, fs in groups.items()}
    config["fill_light_locations"] = [[round(c, 2) for c in n.getField("location").getSFVec3f()] for n in kids
                                      if n.getTypeName() == "PointLight"]
    config["floor_lamp_xy"] = [[round(c, 2) for c in n.getPosition()[:2]] for n in kids if n.getTypeName() == "FloorLight"]
    rp = s.nao.node.getPosition()
    boxes = [(rp[0] - 0.2, rp[0] + 0.2, rp[1] - 0.2, rp[1] + 0.2, 0.0, 0.6)]
    for it in house.ITEMS:
        if it["label"] == "carpet" or it.get("sz", 0) <= 0.02: continue
        boxes.append((it["x"] - it["sx"] / 2, it["x"] + it["sx"] / 2, it["y"] - it["sy"] / 2, it["y"] + it["sy"] / 2,
                      it.get("z", 0.0), it.get("z", 0.0) + it["sz"]))
    pieces = house.wall_pieces()

    def spans(plane):
        axis, val, _ = plane; got = []
        for kind, px1, py1, px2, py2, _, _ in pieces:
            if kind != "wall": continue
            on = (axis == 0 and px1 == px2 and abs(px1 - val) <= house.WALL_T) or \
                 (axis == 1 and py1 == py2 and abs(py1 - val) <= house.WALL_T)
            if on: got.append(tuple(sorted((py1, py2) if axis == 0 else (px1, px2))))
        return got

    def pass_(label):
        rows = {}
        for room, (_, rect, _) in house.ROOMS.items():
            for yaw, face in WALL_FACES.items():
                (vx, vy), plane = view_for(rect, yaw, house.WALL_T)
                R = rot_matrix(yaw, 0.0); cam = (vx, vy, EYE_Z)
                path = os.path.join(out, f"{label}_{room}_{face}.png")
                for _ in range(4):        # the view is only measured when it really stood at the pose (read back)
                    pos_f.setSFVec3f(list(cam)); rot_f.setSFRotation(axis_angle(R)); s.nao.step(20)
                    pos_f.setSFVec3f(list(cam)); rot_f.setSFRotation(axis_angle(R)); s.nao.step(3)
                    capture_supervisor(sup, path)
                    got, rot = pos_f.getSFVec3f(), rot_f.getSFRotation()
                    want = axis_angle(R)
                    if max(abs(got[i] - cam[i]) for i in range(3)) < 0.01 and \
                       abs(rot[3] * rot[2] - want[3] * want[2]) < 0.01: break
                rows[f"{room}/{face}"] = wall_stats(path, R, cam, plane, spans(plane), boxes, house.WALL_H)
                if label != "all_on": os.remove(path)
        ok = [r for r in rows.values() if "median" in r]
        agg = {k: round(sum(r[k] for r in ok) / len(ok), 4) for k in ("saturated_share", "hot_share", "evenness", "median")}
        print(label, json.dumps(agg), flush=True)
        return rows, agg

    results = {"all_on": pass_("all_on")}
    if a.attribute:
        for g, fs in groups.items():
            for f, _ in fs: f.setSFFloat(0.0)
            results[f"without_{g}"] = pass_(f"without_{g}")
            for f, v in fs: f.setSFFloat(v)
    if s._vp is not None: s._vp.release()
    summary = {"tag": a.tag, "started_utc": stamp, "config": config,
               "walls": results["all_on"][0], "mean": results["all_on"][1],
               "attribution": {k: v[1] for k, v in results.items() if k != "all_on"}}
    with open(os.path.join(out, "summary.json"), "w", encoding="utf-8") as fh:
        json.dump(summary, fh, indent=1)
    print("->", out, flush=True)


if __name__ == "__main__":
    main()
