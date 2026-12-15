"""Live readability test of the home-station monitor in the running ORBIT Webots (fix log #101).

    python tools/live/station_readability_live.py --tag before|after [--out DIR]

One session with the home dock and the real MCP tool list (as orbit_mcp_server.py runs it): the robot is put on the
charging ring (load_scene living_room) and charges. The 3D view (Supervisor.exportImage, what a person sees in Webots)
then photographs the monitor from the room at several distances and angles:

    d030 ... d500   straight on, at the monitor's height, 0.3 m to 5.0 m from the screen, field of view 0.8 rad
    zoom500         5.0 m away, field of view 0.10 rad (the view zoomed in on the monitor)
    oblique150      1.5 m away, 45 degrees to the side
    eye250          2.5 m away from a standing person's eye height (1.6 m), looking down at it

then runs a real command (go_to_room kitchen) and photographs the command screen during it and the result screen after
it, at 1.0 m. For every picture it projects the screen's four corners into the image (the Viewpoint's pose and field of
view), crops the screen and measures, from the pixels Webots rendered:
    px_per_layout   screenshot pixels per dashboard layout pixel (768 across the screen)
    contrast        (L98 + 0.05) / (L2 + 0.05) of the linear luminance (text against background)
    edge_sharpness  90th percentile of the luminance gradient / (L98 - L2): higher = sharper text edges
It also measures the real-time factor while the dock runs (simulated / wall seconds over 8 s).
Nothing is retried or filtered. Output: results_experiments/station_readability_<tag>_<stamp>/ summary.json, *.png
"""
import argparse, json, math, os, sys, time
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT); os.chdir(ROOT)
sys.path.insert(0, os.path.join(ROOT, "tools", "live"))

ap = argparse.ArgumentParser(); ap.add_argument("--tag", required=True); ap.add_argument("--out", default=None)
a = ap.parse_args()
OUT = a.out or os.path.join(ROOT, "results_experiments",
                            f"station_readability_{a.tag}_" + time.strftime("%Y%m%dT%H%M%SZ", time.gmtime()))
os.makedirs(OUT, exist_ok=True)

import numpy as np
from PIL import Image
from lighting_live import rot_matrix, axis_angle
from orbit_ros.nao.humanoid import HumanoidSession
from orbit_ros.nao import house
from orbit_ros.nao.screenshot import capture_supervisor

s = HumanoidSession(sim="webots", log_dir=False, memory=False)
nao = s.nao; sup = nao.sup
if getattr(s, "_vp", None) is not None: s._vp.hold()
vp = sup.getFromDef("ORBIT_VIEW")
pos_f, rot_f, fov_f = vp.getField("position"), vp.getField("orientation"), vp.getField("fieldOfView")
fov0 = fov_f.getSFFloat()
station_node = sup.getFromDef("ORBIT_STATION")
station = station_node.getField("customData")
mon = station_node.getPosition()                       # the monitor Robot's origin (screen centre height)
display = next((station_node.getField("children").getMFNode(k) for k in range(station_node.getField("children").getCount())
                if station_node.getField("children").getMFNode(k).getTypeName() == "Display"), None)
MW, MH = house.STATION_MONITOR_SIZE
SCREEN_X = mon[0] - 0.0116                              # the Display plane: 11.6 mm in front of the Robot origin, facing -x
CORNERS = [(SCREEN_X, mon[1] + MW / 2, mon[2] + MH / 2), (SCREEN_X, mon[1] - MW / 2, mon[2] + MH / 2),
           (SCREEN_X, mon[1] - MW / 2, mon[2] - MH / 2), (SCREEN_X, mon[1] + MW / 2, mon[2] - MH / 2)]
R = {"tag": a.tag, "started_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
     "display_px": [display.getField("width").getSFInt32(), display.getField("height").getSFInt32()] if display else None,
     "monitor_centre": [round(v, 4) for v in mon], "views": {}, "states": {}}
print("display", R["display_px"], flush=True)


def basis(yaw, pitch):
    M = rot_matrix(yaw, pitch)
    f = np.array([M[0][0], M[1][0], M[2][0]]); left = np.array([M[0][1], M[1][1], M[2][1]]); up = np.array([M[0][2], M[1][2], M[2][2]])
    return f, -left, up


def project(c, yaw, pitch, fov, w, h):
    f, r, u = basis(yaw, pitch)
    k = (w / 2) / math.tan(fov / 2)
    pts = []
    for p in CORNERS:
        v = np.array(p) - np.array(c)
        pts.append((w / 2 + k * v.dot(r) / v.dot(f), h / 2 - k * v.dot(u) / v.dot(f)))
    return pts


def metrics(img, quad):
    xs, ys = [p[0] for p in quad], [p[1] for p in quad]
    w, h = img.size
    x0, x1 = max(0, int(min(xs)) + 2), min(w, int(max(xs)) - 2)
    y0, y1 = max(0, int(min(ys)) + 2), min(h, int(max(ys)) - 2)
    if x1 - x0 < 8 or y1 - y0 < 8: return None, None
    crop = img.crop((x0, y0, x1, y1))
    a8 = np.asarray(crop.convert("RGB"), dtype=np.float64) / 255.0
    lin = np.where(a8 <= 0.04045, a8 / 12.92, ((a8 + 0.055) / 1.055) ** 2.4)
    L = lin @ np.array([0.2126, 0.7152, 0.0722])
    l2, l98 = np.percentile(L, 2), np.percentile(L, 98)
    s8 = np.asarray(crop.convert("L"), dtype=np.float64) / 255.0
    gx, gy = np.zeros_like(s8), np.zeros_like(s8)
    gx[:, 1:-1] = (s8[:, 2:] - s8[:, :-2]) / 2; gy[1:-1, :] = (s8[2:, :] - s8[:-2, :]) / 2
    g = np.hypot(gx, gy)
    s2, s98 = np.percentile(s8, 2), np.percentile(s8, 98)
    full_quad = min(xs) >= 0 and min(ys) >= 0 and max(xs) <= w and max(ys) <= h
    return crop, {"crop_box": [x0, y0, x1, y1], "screen_fully_in_view": bool(full_quad),
                  "px_per_layout": round((max(xs) - min(xs)) / 768.0, 3),
                  "contrast": round(float((l98 + 0.05) / (l2 + 0.05)), 2),
                  "edge_sharpness": round(float(np.percentile(g, 90) / max(1e-6, s98 - s2)), 4),
                  "L2": round(float(l2), 4), "L98": round(float(l98), 4)}


def view(name, c, tgt, fov, settle=30):
    yaw = math.degrees(math.atan2(tgt[1] - c[1], tgt[0] - c[0]))
    pitch = math.degrees(math.atan2(c[2] - tgt[2], math.hypot(tgt[0] - c[0], tgt[1] - c[1])))
    ok = False
    for _ in range(4):
        pos_f.setSFVec3f(list(c)); rot_f.setSFRotation(axis_angle(rot_matrix(yaw, pitch))); fov_f.setSFFloat(fov)
        nao.step(settle); pos_f.setSFVec3f(list(c)); rot_f.setSFRotation(axis_angle(rot_matrix(yaw, pitch))); nao.step(3)
        path = os.path.join(OUT, f"{name}.png")
        capture_supervisor(sup, path)
        got = pos_f.getSFVec3f()
        if max(abs(got[i] - c[i]) for i in range(3)) < 0.01: ok = True; break
    img = Image.open(path)
    quad = project(c, yaw, pitch, fov, *img.size)
    crop, m = metrics(img, quad)
    if crop is not None: crop.save(os.path.join(OUT, f"{name}_screen.png"))
    R["views"][name] = {"camera": [round(v, 3) for v in c], "yaw_deg": round(yaw, 2), "pitch_deg": round(pitch, 2),
                        "fov_rad": fov, "image_px": list(img.size), "pose_verified": ok,
                        "distance_m": round(math.dist(c, (SCREEN_X, mon[1], mon[2])), 3),
                        "screen_quad_px": [[round(x, 1), round(y, 1)] for x, y in quad], "metrics": m,
                        "customData": station.getSFString()[:200], "sim_t": round(sup.getTime(), 2)}
    print(name, json.dumps(m), flush=True)


ctr = (SCREEN_X, mon[1], mon[2])
try:
    from orbit_ros.nao.mcp_server import HumanoidMcpServer
    HumanoidMcpServer(s, "station-readability")                 # sets s.mcp_tool_names from the real tools/list
    s.load_scene("living_room")
    d = s.enable_home_dock(idle_return_s=900, start_level=62.0)
    t0 = time.time()
    while d.state != "charging" and time.time() - t0 < 30: time.sleep(0.3)
    time.sleep(4)
    R["dock_state"] = d.state
    st0, w0 = sup.getTime(), time.time(); time.sleep(8.0)       # the dock's idle loop steps the simulation
    R["real_time_factor_docked"] = round((sup.getTime() - st0) / (time.time() - w0), 3)
    print("RTF", R["real_time_factor_docked"], flush=True)
    with d.lock:
        for dist in (0.3, 0.6, 1.0, 2.0, 3.5, 5.0):
            view(f"d{int(dist * 100):03d}", (SCREEN_X - dist, mon[1], mon[2]), ctr, 0.8)
        view("zoom500", (SCREEN_X - 5.0, mon[1], mon[2]), ctr, 0.10)
        view("oblique150", (SCREEN_X - 1.5 * math.cos(math.radians(45)), mon[1] - 1.5 * math.sin(math.radians(45)), mon[2]), ctr, 0.8)
        view("eye250", (SCREEN_X - 2.5, mon[1], 1.6), ctr, 0.8)
        R["states"]["charging"] = station.getSFString()

    shots = {"n": 0}
    def progress(info):                                         # runs inside the command, between motions
        shots["n"] += 1
        if shots["n"] == 4:
            d.on_step()
            view("command_d100", (SCREEN_X - 1.0, mon[1], mon[2]), ctr, 0.8, settle=4)
            R["states"]["command"] = station.getSFString()
    s._task_progress_callback = progress
    r = s.robot_call("go_to_room", {"room": "kitchen"})
    s._task_progress_callback = None
    R["go_to_room"] = {"status": r["status"], "message": r.get("message")}
    with d.lock:
        view("result_d100", (SCREEN_X - 1.0, mon[1], mon[2]), ctr, 0.8)
        R["states"]["result"] = station.getSFString()
    d.stop()
finally:
    fov_f.setSFFloat(fov0)
    if getattr(s, "_vp", None) is not None: s._vp.release()
    json.dump(R, open(os.path.join(OUT, "summary.json"), "w"), indent=1, default=str)
    print("OUT", OUT, flush=True)
