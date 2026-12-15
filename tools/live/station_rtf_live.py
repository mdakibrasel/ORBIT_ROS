"""Real-time factor of the running ORBIT Webots while the NAO is docked and the station monitor animates (fix log #101).

    python tools/live/station_rtf_live.py --tag NAME [--windows 6] [--seconds 10]

Same setup as station_readability_live.py (MCP tool list, living_room scene, home dock charging from 62 %), the 3D view
fixed 1 m in front of the monitor (so every run renders the same view), then the real-time factor
(simulated s / wall s) in `windows` consecutive windows of `seconds` each. Used to compare station controller builds:
run once per build, the world reloaded between (the station controller starts with the world).
Output: results_experiments/station_rtf_<tag>_<stamp>/summary.json (each window, mean, min, max, the station exe SHA-256)
"""
import argparse, hashlib, json, math, os, statistics, sys, time
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT); os.chdir(ROOT)
sys.path.insert(0, os.path.join(ROOT, "tools", "live"))

ap = argparse.ArgumentParser(); ap.add_argument("--tag", required=True)
ap.add_argument("--windows", type=int, default=6); ap.add_argument("--seconds", type=float, default=10.0)
a = ap.parse_args()
OUT = os.path.join(ROOT, "results_experiments", f"station_rtf_{a.tag}_" + time.strftime("%Y%m%dT%H%M%SZ", time.gmtime()))
os.makedirs(OUT, exist_ok=True)

from lighting_live import rot_matrix, axis_angle
from orbit_ros.nao.humanoid import HumanoidSession

EXE = os.path.join(ROOT, "webots", "controllers", "orbit_station", "orbit_station.exe")
s = HumanoidSession(sim="webots", log_dir=False, memory=False)
nao = s.nao; sup = nao.sup
if getattr(s, "_vp", None) is not None: s._vp.hold()
vp = sup.getFromDef("ORBIT_VIEW")
pos_f, rot_f, fov_f = vp.getField("position"), vp.getField("orientation"), vp.getField("fieldOfView")
fov0 = fov_f.getSFFloat()
mon = sup.getFromDef("ORBIT_STATION").getPosition()
R = {"tag": a.tag, "started_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
     "station_exe_sha256": hashlib.sha256(open(EXE, "rb").read()).hexdigest(), "windows": []}
try:
    from orbit_ros.nao.mcp_server import HumanoidMcpServer
    HumanoidMcpServer(s, "station-rtf")
    s.load_scene("living_room")
    d = s.enable_home_dock(idle_return_s=900, start_level=62.0)
    t0 = time.time()
    while d.state != "charging" and time.time() - t0 < 30: time.sleep(0.3)
    time.sleep(4)
    R["dock_state"] = d.state
    with d.lock:
        cam = (mon[0] - 0.0116 - 1.0, mon[1], mon[2])
        pos_f.setSFVec3f(list(cam)); rot_f.setSFRotation(axis_angle(rot_matrix(0.0, 0.0))); fov_f.setSFFloat(0.8)
        nao.step(5)
    for k in range(a.windows):
        st0, w0 = sup.getTime(), time.time(); time.sleep(a.seconds)       # the dock's idle loop steps the simulation
        rtf = round((sup.getTime() - st0) / (time.time() - w0), 3)
        R["windows"].append(rtf); print("window", k, "RTF", rtf, flush=True)
    R["dock_state_end"] = d.state
    w = R["windows"]
    R.update(mean=round(statistics.mean(w), 3), min=min(w), max=max(w),
             stdev=round(statistics.stdev(w), 3) if len(w) > 1 else 0.0)
    print("RTF mean", R["mean"], "min", R["min"], "max", R["max"], flush=True)
finally:
    with open(os.path.join(OUT, "summary.json"), "w") as f: json.dump(R, f, indent=1)
    try: fov_f.setSFFloat(fov0)
    except Exception: pass
    print("OUT", OUT, flush=True)
    os._exit(0)
