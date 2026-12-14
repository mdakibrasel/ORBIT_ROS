"""Live check of the RGB charging platform: NAO standing on it, every lighting state photographed in Webots.

    python tools/live/dock_rgb_live.py          # Webots running orbit_house.wbt (WEBOTS_CONTROLLER_URL to override)

Part 1 (display states): the station's customData is written directly, one state at a time (charging, full,
task_received, returning, standby, error, empty = dock service off), and the platform is photographed twice per state
0.5 s apart (the animation must move between the two). This only exercises the lights; nothing is claimed about charging.
Part 2 (real dock): HomeDock is enabled, so the state comes from the measured pose and the integrated battery; the test
records what the dock really published and photographs it. Also recorded: the robot's origin height on the platform
(soles on the deck slab, not sunk) and the simulation speed with the lights animating.

Output: results_experiments/dock_rgb_<stamp>/ summary.json and <state>_<view>_<a|b>.png
"""
import json, math, os, sys, time
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT); sys.path.insert(0, os.path.join(ROOT, "tools", "live"))
from orbit_ros.nao import house
from orbit_ros.nao.humanoid import HumanoidSession
from house_views_live import shoot

out = os.path.join(ROOT, "results_experiments", "dock_rgb_" + time.strftime("%Y%m%dT%H%M%SZ", time.gmtime()))
os.makedirs(out, exist_ok=True)
px, py = house.HOME_STATION["park"]
VIEWS = {"front": (px - 1.15, py, 0.95, 0, 34, 0.95),          # from the room, looking at the dock
         "high": (px - 0.75, py - 0.75, 1.35, 45, 52, 0.9)}     # diagonal, steep: the rings around the feet
EXTRA_VIEWS = {"top": (px + 0.02, py, 1.75, 0, 89, 0.62),       # straight down: ring symmetry and alignment
               "side": (px, py - 1.25, 0.42, 90, 12, 0.85),     # low from the side: flush rings, feet on the deck
               "normal": (2.6, 1.6, 1.55, 28, 22, 1.0)}         # an ordinary view across the living room
PAN_VIEWS = {"pan_top": (4.3, 7.6, 2.4, 90, 89, 0.9), "pan_front": (4.21, 7.05, 1.25, 90, 35, 0.75),
             "pan_side": (3.75, 7.25, 1.2, 35, 28, 0.75), "pan_graze": (4.21, 6.95, 0.955, 90, 0, 0.5)}
STATES = [("charging", "charging|62.0|95||"), ("full", "full|100.0|||"), ("task_received", "task_received|80.0||go_to_room|"),
          ("returning", "returning|40.0|||"), ("standby", "standby|78.0|||"), ("error", "error|64.0|||robot fallen"),
          ("offline", "")]

s = HumanoidSession(sim="webots", log_dir=False)
nao, sup = s.nao, s.nao.sup
nao.step(40)
x, y, yaw, fallen = nao.pose()
summary = {"start_pose": {"x": round(x, 3), "y": round(y, 3), "yaw": round(yaw, 1), "fallen": fallen,
                          "dist_to_park_m": round(math.dist((x, y), (px, py)), 3),
                          "origin_z": round(nao.node.getPosition()[2], 4),
                          "expected_origin_z": round(house.NAO_STAND_Z + house.STATION_STAND_Z, 4)}}
field = sup.getFromDef("ORBIT_STATION").getField("customData")
defs = {d: sup.getFromDef(d) is not None for d in
        ["ST_LED_0", "ST_LED_47", "ST_OLED_0", "ST_OLED_47", "ST_HALO", "ST_ACCENT", "ST_BACK_LED", "ST_RIM", "ST_CORE",
         "ST_RING_LIGHT"]}
summary["nodes_found"] = defs
print("nodes", defs, flush=True)
led = lambda d: [round(v, 3) for v in sup.getFromDef(d).getField("emissiveColor").getSFColor()]
states = {}
for name, data in STATES:
    field.setSFString(data); nao.step(60)                       # 1.9 s: the crossfade (0.25 s) has settled
    a = {d: led(d) for d in ("ST_OLED_0", "ST_OLED_12", "ST_LED_0", "ST_HALO", "ST_CORE")}
    shoot(s, out, VIEWS, prefix=f"{name}_a_")
    nao.step(16)
    b = {d: led(d) for d in ("ST_OLED_0", "ST_OLED_12", "ST_LED_0", "ST_HALO", "ST_CORE")}
    shoot(s, out, {"front": VIEWS["front"]}, prefix=f"{name}_b_")
    light = sup.getFromDef("ST_RING_LIGHT")
    states[name] = {"customData": data, "colours_a": a, "colours_b": b,
                    "animated": any(max(abs(p - q) for p, q in zip(a[d], b[d])) > 0.02 for d in a),
                    "light_intensity": round(light.getField("intensity").getSFFloat(), 3),
                    "light_colour": [round(v, 2) for v in light.getField("color").getSFColor()]}
    print(name, states[name]["animated"], a["ST_OLED_0"], a["ST_HALO"], flush=True)
summary["display_states"] = states

field.setSFString("charging|62.0|95||"); nao.step(60)
summary["extra_views"] = shoot(s, out, EXTRA_VIEWS, prefix="charging_")
summary["pan_views"] = shoot(s, out, PAN_VIEWS, prefix="")
t0, s0 = time.monotonic(), sup.getTime()
nao.step(500)                                                   # 16 s of simulated time with every light animating
summary["sim_speed_animating"] = round((sup.getTime() - s0) / (time.monotonic() - t0), 2)

field.setSFString("")
s.load_scene("living_room")                                     # setup only: the scene start is the parking pose itself
d = s.enable_home_dock(idle_return_s=600, start_level=62.0)    # part 2: the real dock decides the state
t0 = time.monotonic()
while d.state != "charging" and time.monotonic() - t0 < 30: time.sleep(0.3)
time.sleep(3)
summary["real_dock"] = {"state": d.state, "published": field.getSFString(), "status": d.status()}
shoot(s, out, VIEWS, prefix="real_dock_")
d.stop()
json.dump(summary, open(os.path.join(out, "summary.json"), "w"), indent=1, default=str)
print(json.dumps({k: summary[k] for k in ("start_pose", "nodes_found", "sim_speed_animating")}, indent=1, default=str))
print("real dock:", summary["real_dock"]["state"], summary["real_dock"]["published"])
print(out, flush=True)
