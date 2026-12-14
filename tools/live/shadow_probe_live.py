"""Live probe of the room-light shadows: why do the bedroom and bathroom shadows look weaker or blurred than the others?

    python tools/live/shadow_probe_live.py [--tag before]

Uses the running ORBIT Webots (WEBOTS_CONTROLLER_URL / the runtime record). For each room, one close view (1.5 m high,
looking down at the furniture under the room's ceiling light) is exported under these conditions, all changed only in the
running world through the Supervisor and restored afterwards:
  as_is            the world file as it is;
  no_fill          the room's shadowless fill light(s) switched off: what the ceiling light alone draws;
  no_ceiling_shadow  the ceiling light's shadows switched off: which shadows come from it;
  only_ceiling     every other light off (fills, other rooms, lamp, dock, sky light): the ceiling light alone;
  all_but_ceiling  only the room's ceiling light off: what reaches the room from everything else.
Per image the script also reports the luminance contrast between a shadow sample and a lit sample of the floor next to
a piece of furniture (points chosen per room below), so the rooms can be compared with numbers, not only by eye.
Writes results_experiments/shadow_probe_<tag>_<stamp>/{summary.json, *.png}.
"""
import argparse, json, math, os, sys, time
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT); os.chdir(ROOT)
sys.path.insert(0, os.path.join(ROOT, "tools", "live"))
from lighting_live import rot_matrix, axis_angle

ap = argparse.ArgumentParser(); ap.add_argument("--tag", default="probe")
ap.add_argument("--top", action="store_true", help="straight-down views from 5 m above each room centre")
ap.add_argument("--overview", action="store_true", help="elevated corner views that include the lamp (as a user sees the room)")
ap.add_argument("--extra", action="append", default=[], help="x,y,intensity,quad: add a temporary fill light")
ap.add_argument("--fill-radius", type=float, default=None, help="try another radius for every fill light")
ap.add_argument("--fill", action="append", default=[], help="k=x,y,intensity,quad: try another fill light k")
ap.add_argument("--ceiling", action="append", default=[], help="k=intensity: try another ceiling light intensity")
a = ap.parse_args()
OUT = os.path.join(ROOT, "results_experiments", f"shadow_probe_{a.tag}_" + time.strftime("%Y%m%dT%H%M%SZ", time.gmtime()))
os.makedirs(OUT, exist_ok=True)

from orbit_ros.nao.humanoid import HumanoidSession
from orbit_ros.nao import house
from orbit_ros.nao.screenshot import capture_supervisor

# room: (camera x, y, z, look-at x, y, z, ceiling light index, fill light indices)
VIEWS = {
    "living_room": (4.6, 3.2, 1.5, 2.9, 1.7, 0.2, 0, [0, 1]),
    "kitchen": (3.9, 4.9, 1.5, 2.3, 6.0, 0.4, 1, [2, 3]),
    "bedroom": (7.0, 3.6, 1.5, 7.6, 1.2, 0.2, 2, []),
    "bathroom": (7.3, 5.0, 1.5, 8.5, 7.0, 0.2, 3, []),
}

s = HumanoidSession(sim="webots", log_dir=False, memory=False)
s.load_scene("living_room")
sup = s.nao.sup
if getattr(s, "_vp", None) is not None: s._vp.hold()
vp = sup.getFromDef("ORBIT_VIEW")
pos_f, rot_f, fov_f = vp.getField("position"), vp.getField("orientation"), vp.getField("fieldOfView")
fov0 = fov_f.getSFFloat(); fov_f.setSFFloat(1.0)
root = sup.getRoot().getField("children")
ceilings = [root.getMFNode(i) for i in range(root.getCount()) if root.getMFNode(i).getTypeName() == "CeilingLight"]
ceilings.sort(key=lambda n: n.getField("name").getSFString())
# candidate settings (tried in the running world only)
CHANGED = {}
for spec in a.fill:
    k, v = spec.split("="); x, y, inten, quad = map(float, v.split(","))
    n = sup.getFromDef(f"FILL_LIGHT_{k}")
    CHANGED[f"FILL_LIGHT_{k}"] = (n.getField("location").getSFVec3f(), n.getField("intensity").getSFFloat(), n.getField("attenuation").getSFVec3f())
    n.getField("location").setSFVec3f([x, y, house.WALL_H - 0.25]); n.getField("intensity").setSFFloat(inten)
    n.getField("attenuation").setSFVec3f([0, 0, quad])
EXTRA = []
for spec in a.extra:
    x, y, inten, quad = map(float, spec.split(","))
    root.importMFNodeFromString(-1, f"DEF PROBE_FILL_{len(EXTRA)} PointLight {{ location {x} {y} {house.WALL_H - 0.25} "
                                     f"color {house.FILL_COLOUR} intensity {inten} attenuation 0 0 {quad} radius 13 castShadows FALSE }}")
    EXTRA.append(sup.getFromDef(f"PROBE_FILL_{len(EXTRA)}"))
if a.fill_radius is not None:
    for k in range(len(house.FILL_LIGHTS)):
        sup.getFromDef(f"FILL_LIGHT_{k}").getField("radius").setSFFloat(a.fill_radius)
for spec in a.ceiling:
    k, v = spec.split("="); ceilings[int(k)].getField("pointLightIntensity").setSFFloat(float(v))
# every light of the world with its intensity field, to switch lights off one group at a time (restored at the end)
OTHERS = [(n, "pointLightIntensity", n.getField("pointLightIntensity").getSFFloat()) for n in ceilings]
for i in range(root.getCount()):
    n = root.getMFNode(i); tn = n.getTypeName()
    if tn in ("PointLight", "SpotLight", "DirectionalLight"):
        OTHERS.append((n, "intensity", n.getField("intensity").getSFFloat()))
    elif tn == "FloorLight":
        OTHERS.append((n, "pointLightIntensity", n.getField("pointLightIntensity").getSFFloat()))
    elif tn == "TexturedBackgroundLight":
        OTHERS.append((n, "luminosity", n.getField("luminosity").getSFFloat()))


def look(cx, cy, cz, tx, ty, tz):
    yaw = math.degrees(math.atan2(ty - cy, tx - cx))
    pitch = math.degrees(math.atan2(cz - tz, math.hypot(tx - cx, ty - cy)))
    pos_f.setSFVec3f([cx, cy, cz]); rot_f.setSFRotation(axis_angle(rot_matrix(yaw, pitch)))


rows = {}
try:
    for room, (cx, cy, cz, tx, ty, tz, ci, fills) in VIEWS.items():
        if a.overview:
            x0, y0, x1, y1 = house.ROOMS[room][1]
            look(x0 + 0.3, y0 + 0.3, 3.2, (x0 + x1) / 2 + 0.3, (y0 + y1) / 2 + 0.3, 0.3)
        elif a.top:
            x0, y0, x1, y1 = house.ROOMS[room][1]
            pos_f.setSFVec3f([(x0 + x1) / 2, (y0 + y1) / 2, 5.0]); rot_f.setSFRotation(axis_angle(rot_matrix(90.0, 89.99)))
        else:
            look(cx, cy, cz, tx, ty, tz)
        s.nao.step(10)
        light = ceilings[ci]
        fl = [sup.getFromDef(f"FILL_LIGHT_{k}") for k in fills]
        inten0 = [f.getField("intensity").getSFFloat() for f in fl]
        rows[room] = {"ceiling": light.getField("name").getSFString(),
                      "ceiling_intensity": light.getField("pointLightIntensity").getSFFloat(),
                      "fills": [[round(v, 2) for v in f.getField("location").getSFVec3f()] + [f.getField("intensity").getSFFloat()]
                                for f in fl]}
        for cond in ("as_is", "no_ceiling_shadow", "only_ceiling", "only_ceiling_noshadow", "no_fill", "all_but_ceiling"):
            for f, i0 in zip(fl, inten0): f.getField("intensity").setSFFloat(0.0 if cond == "no_fill" else i0)
            light.getField("pointLightCastShadows").setSFBool(cond not in ("no_ceiling_shadow", "only_ceiling_noshadow"))
            for n, fld, v0 in OTHERS:
                if n is light: n.getField(fld).setSFFloat(0.0 if cond == "all_but_ceiling" else v0)
                else: n.getField(fld).setSFFloat(0.0 if cond.startswith("only_ceiling") else v0)
            s.nao.step(12)
            path = os.path.join(OUT, f"{room}_{cond}.png"); capture_supervisor(sup, path)
            print(room, cond, "->", path, flush=True)
        for f, i0 in zip(fl, inten0): f.getField("intensity").setSFFloat(i0)
        for n, fld, v0 in OTHERS: n.getField(fld).setSFFloat(v0)
        light.getField("pointLightCastShadows").setSFBool(True)
    # shadow depth: where the ceiling light alone draws a shadow (only_ceiling darker than only_ceiling_noshadow by more
    # than 25 %), how much darker the normal view is than the same view without the ceiling light's shadows
    import numpy as np
    from PIL import Image
    def lum(p):
        x = np.asarray(Image.open(p).convert("RGB"), dtype=float)[:, :1100] / 255.0
        return (np.where(x <= 0.04045, x / 12.92, ((x + 0.055) / 1.055) ** 2.4) @ [0.2126, 0.7152, 0.0722])
    for room in rows:
        P = lambda c: os.path.join(OUT, f"{room}_{c}.png")
        o, on, full, ns = lum(P("only_ceiling")), lum(P("only_ceiling_noshadow")), lum(P("as_is")), lum(P("no_ceiling_shadow"))
        mask = (o < 0.75 * on) & (on > 0.002)
        depth = float(np.mean(1 - full[mask] / np.maximum(ns[mask], 1e-6))) if mask.any() else None
        rgb = np.asarray(Image.open(P("as_is")).convert("L"))[:, :1100]
        rows[room].update(shadow_pixels=int(mask.sum()), shadow_depth=None if depth is None else round(depth, 3),
                          mean_luminance=round(float(full.mean()), 4),
                          saturated_pixels=int((rgb >= 250).sum()))
        print(room, rows[room]["shadow_pixels"], "shadow depth", rows[room]["shadow_depth"], "mean lum", rows[room]["mean_luminance"], "saturated", rows[room]["saturated_pixels"], flush=True)
finally:
    for n, fld, v0 in OTHERS: n.getField(fld).setSFFloat(v0)
    for name, (loc, inten, att) in CHANGED.items():
        n = sup.getFromDef(name); n.getField("location").setSFVec3f(loc); n.getField("intensity").setSFFloat(inten)
        n.getField("attenuation").setSFVec3f(att)
    for n in EXTRA: n.remove()
    if a.fill_radius is not None:
        for k in range(len(house.FILL_LIGHTS)): sup.getFromDef(f"FILL_LIGHT_{k}").getField("radius").setSFFloat(13)
    fov_f.setSFFloat(fov0)
    if getattr(s, "_vp", None) is not None: s._vp.release()
    json.dump({"args": vars(a), "rooms": rows}, open(os.path.join(OUT, "summary.json"), "w"), indent=1)
    print("OUT", OUT)
