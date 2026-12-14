"""Live check of the animated charging-dock lights (three rings, core, floor glow) in Webots.

    python tools/live/dock_led_anim_live.py      # Webots running orbit_house.wbt (WEBOTS_CONTROLLER_URL to override)

What it measures, all in simulated time (the station controller animates on simulation time, not wall time):
  1. per state (standby = idle, charging, full, error, task_received, returning): the emissive colour of sample segments
     of the outer (ST_OLED), middle (ST_LED) and inner (ST_ILED) rings and the core, sampled every basic step for 3 s.
     "animated" = something moves; "max_step_delta" = the largest change between two consecutive steps (flicker check:
     a smooth animation changes little per 32 ms step).
  2. transitions written in order through customData: standby -> charging -> full (completion pulse) -> error ->
     standby (leaving the dock). Each is sampled every step for 4 s, so the crossfade and the pulse show in the trace.
  3. frame sequences (one fixed camera, a frame every ~0.1 s) for charging, full-after-charging and error; they are
     joined into animated GIFs with Pillow.
  4. the real dock: HomeDock decides the state from the measured pose (robot parked = charging), then the robot is
     moved off the platform (setup teleport) and the published state must leave "charging" by itself.
  5. simulation reset: after Supervisor.simulationReset() the station controller restarts; the lights must come back
     (idle/offline state from the world's customData) without the Python session failing.

Output: results_experiments/dock_led_anim_<stamp>/ summary.json, *.png, *.gif
"""
import json, math, os, sys, time
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT); sys.path.insert(0, os.path.join(ROOT, "tools", "live"))
from orbit_ros.nao import house
from orbit_ros.nao.humanoid import HumanoidSession
from orbit_ros.nao.screenshot import capture_supervisor
from house_views_live import shoot, axis_angle, rot_matrix

out = os.path.join(ROOT, "results_experiments", "dock_led_anim_" + time.strftime("%Y%m%dT%H%M%SZ", time.gmtime()))
os.makedirs(out, exist_ok=True)
px, py = house.HOME_STATION["park"]
VIEWS = {"front": (px - 1.15, py, 0.95, 0, 34, 0.95), "high": (px - 0.75, py - 0.75, 1.35, 45, 52, 0.9),
         "top": (px + 0.02, py, 1.75, 0, 89, 0.62)}
FILM = (px - 0.75, py - 0.75, 1.35, 45, 52, 0.9)              # fixed camera for the frame sequences
SAMPLES = ["ST_OLED_0", "ST_OLED_12", "ST_LED_0", "ST_LED_12", "ST_ILED_0", "ST_ILED_8", "ST_CORE", "ST_HALO"]
STATES = {"standby": "standby|78.0|||", "charging": "charging|62.0|95||", "full": "full|100.0|||",
          "error": "error|64.0|||robot fallen", "task_received": "task_received|80.0||go_to_room|",
          "returning": "returning|40.0|||"}

s = HumanoidSession(sim="webots", log_dir=False)
nao, sup = s.nao, s.nao.sup
nao.step(40)
dt = sup.getBasicTimeStep() / 1000.0
field = sup.getFromDef("ORBIT_STATION").getField("customData")
summary = {"basic_time_step_s": dt}
names = ["ST_LED_0", "ST_LED_47", "ST_OLED_0", "ST_OLED_47", "ST_ILED_0", "ST_ILED_31", "ST_CORE", "ST_HALO",
         "ST_RING_LIGHT"]
summary["nodes_found"] = {d: sup.getFromDef(d) is not None for d in names}
print("nodes", summary["nodes_found"], flush=True)
fields = {d: sup.getFromDef(d).getField("emissiveColor") for d in SAMPLES}
light = sup.getFromDef("ST_RING_LIGHT").getField("intensity")


def sample():
    return {d: [round(v, 4) for v in f.getSFColor()] for d, f in fields.items()}


def trace(seconds):
    """Sample every basic step; return the samples, the simulated times and the largest per-step change."""
    rows, ts, lights = [], [], []
    for _ in range(int(round(seconds / dt))):
        nao.step(1); rows.append(sample()); ts.append(round(sup.getTime(), 3)); lights.append(light.getSFFloat())
    jump = max(max(abs(p - q) for p, q in zip(a[d], b[d])) for a, b in zip(rows, rows[1:]) for d in SAMPLES)
    moved = {d: round(max(max(r[d]) for r in rows) - min(max(r[d]) for r in rows), 3) for d in SAMPLES}
    return rows, ts, round(jump, 4), moved, [round(v, 3) for v in lights]


def mean_rgb(row, prefix):
    vals = [row[d] for d in SAMPLES if d.startswith(prefix)]
    return [round(sum(v[i] for v in vals) / len(vals), 3) for i in range(3)]


def film(tag, frames, every_steps=3):
    """Fixed camera, one frame every few steps; returns the frame paths."""
    from PIL import Image
    node = sup.getFromDef("ORBIT_VIEW")
    x, y, z, yaw, pitch, fov = FILM
    vp = getattr(s, "_vp", None)
    if vp is not None: vp.hold()
    node.getField("fieldOfView").setSFFloat(fov); node.getField("position").setSFVec3f([x, y, z])
    node.getField("orientation").setSFRotation(axis_angle(rot_matrix(yaw, pitch))); nao.step(2)
    paths = []
    for k in range(frames):
        p = os.path.join(out, f"film_{tag}_{k:03d}.png"); capture_supervisor(sup, p); paths.append(p); nao.step(every_steps)
    imgs = [Image.open(p).convert("RGB").resize((480, int(480 * Image.open(p).height / Image.open(p).width))) for p in paths]
    gif = os.path.join(out, f"film_{tag}.gif")
    imgs[0].save(gif, save_all=True, append_images=imgs[1:], duration=int(every_steps * dt * 1000), loop=0)
    return {"frames": len(paths), "sim_interval_s": round(every_steps * dt, 3), "gif": os.path.basename(gif)}


# 1. each state on its own
per_state = {}
for name, data in STATES.items():
    field.setSFString(data); nao.step(int(1.5 / dt))
    rows, ts, jump, moved, lights = trace(3.0)
    per_state[name] = {"customData": data, "max_step_delta": jump, "range_per_sample": moved,
                       "animated": max(moved.values()) > 0.02,
                       "outer_mean_rgb": mean_rgb(rows[0], "ST_OLED"), "mid_mean_rgb": mean_rgb(rows[0], "ST_LED"),
                       "inner_mean_rgb": mean_rgb(rows[0], "ST_ILED"), "core_rgb": rows[0]["ST_CORE"],
                       "light_intensity_min_max": [min(lights), max(lights)]}
    shoot(s, out, VIEWS, prefix=f"state_{name}_")
    print(name, "animated", per_state[name]["animated"], "max step", jump, flush=True)
summary["states"] = per_state

# 2. transitions in order (the full-state completion pulse comes right after charging)
transitions = []
for frm, to in [("offline", "standby"), ("standby", "charging"), ("charging", "full"), ("full", "error"),
                ("error", "standby")]:
    if frm == "offline": field.setSFString(""); nao.step(int(1.5 / dt))
    else: field.setSFString(STATES[frm]); nao.step(int(2.0 / dt))
    field.setSFString(STATES[to])
    rows, ts, jump, moved, lights = trace(4.0)
    core = [max(r["ST_CORE"]) for r in rows]
    green = [r["ST_ILED_0"][1] - max(r["ST_ILED_0"][0], r["ST_ILED_0"][2]) for r in rows]
    transitions.append({"from": frm, "to": to, "max_step_delta": jump,
                        "start_inner": rows[0]["ST_ILED_0"], "end_inner": rows[-1]["ST_ILED_0"],
                        "start_outer": rows[0]["ST_OLED_0"], "end_outer": rows[-1]["ST_OLED_0"],
                        "core_peak": round(max(core), 3), "core_peak_at_s": round(ts[core.index(max(core))] - ts[0], 2),
                        "core_end": round(core[-1], 3), "inner_green_dominant_at_end": green[-1] > 0.05,
                        "light_intensity_start_end": [lights[0], lights[-1]]})
    print(frm, "->", to, "max step", jump, "core peak", transitions[-1]["core_peak"],
          "at", transitions[-1]["core_peak_at_s"], flush=True)
summary["transitions"] = transitions

# 3. frame sequences
summary["films"] = {}
field.setSFString(STATES["charging"]); nao.step(int(1.5 / dt))
summary["films"]["charging"] = film("charging", 40)
field.setSFString(STATES["full"])
summary["films"]["full_after_charging"] = film("full", 40)
field.setSFString(STATES["error"]); nao.step(int(1.0 / dt))
summary["films"]["error"] = film("error", 30)
field.setSFString(STATES["standby"]); nao.step(int(1.0 / dt))
summary["films"]["standby"] = film("standby", 30, every_steps=6)
print("films", summary["films"], flush=True)

t0, s0 = time.monotonic(), sup.getTime()
field.setSFString(STATES["charging"]); nao.step(500)
summary["sim_speed_animating"] = round((sup.getTime() - s0) / (time.monotonic() - t0), 2)

# 4. the real dock decides the state; then the robot leaves the platform
field.setSFString("")
s.load_scene("living_room")                                     # setup only: the scene start is the parking pose
d = s.enable_home_dock(idle_return_s=600, start_level=62.0)
t0 = time.monotonic()
while d.state != "charging" and time.monotonic() - t0 < 30: time.sleep(0.3)
time.sleep(2)
real = {"docked": {"state": d.state, "published": field.getSFString()}}
shoot(s, out, {"front": VIEWS["front"], "high": VIEWS["high"]}, prefix="real_docked_")
d.auto_return = False                                           # keep it off the dock for the check
tr = nao.node.getField("translation"); p0 = tr.getSFVec3f()
tr.setSFVec3f([p0[0] - 0.6, p0[1], p0[2]]); nao.node.resetPhysics()    # setup teleport: off the platform
t0 = time.monotonic()
while d.state == "charging" and time.monotonic() - t0 < 20: time.sleep(0.3)
time.sleep(2)
real["left"] = {"state": d.state, "published": field.getSFString(), "inner": sup.getFromDef("ST_ILED_0").getField(
    "emissiveColor").getSFColor()}
shoot(s, out, {"front": VIEWS["front"], "high": VIEWS["high"]}, prefix="real_left_")
d.stop()
summary["real_dock"] = real
print("real dock", real, flush=True)

# 5. simulation reset: the station controller restarts and the lights come back
before = sample()
sup.simulationReset(); nao.step(int(2.0 / dt))
after_rows, _, jump, moved, _ = trace(2.0)
summary["reset"] = {"customData_after": field.getSFString(), "max_step_delta_after": jump,
                    "animated_after": max(moved.values()) > 0.02, "inner_after": after_rows[-1]["ST_ILED_0"],
                    "outer_after": after_rows[-1]["ST_OLED_0"], "before_inner": before["ST_ILED_0"],
                    "session_alive": True}
shoot(s, out, {"front": VIEWS["front"]}, prefix="after_reset_")
print("reset", summary["reset"], flush=True)

json.dump(summary, open(os.path.join(out, "summary.json"), "w"), indent=1, default=str)
print(out, flush=True)
