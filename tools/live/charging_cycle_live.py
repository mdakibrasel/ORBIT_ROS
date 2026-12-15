"""Live charging cycle for the thesis figure: the NAO charges on its station (battery measured rising), leaves the
station with two walking cycles, stands away from it (not charging), walks back with go_to_station and charges again.
At every stage two unedited Supervisor exports are taken (a wide view with the robot and the station, and the wall
monitor head-on), and the dock status (state, battery %, docked, offset) is recorded with the simulated time.
Nothing is set by hand after the start level: charging and docking come from the measured pose only.

    python tools/live/charging_cycle_live.py      # Webots running orbit_house.wbt

Output: results_experiments/charging_cycle_<stamp>/ (summary.json, battery.json, publish_log.json, *.png)
"""
import json, math, os, sys, time
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT); sys.path.insert(0, os.path.join(ROOT, "tools", "live"))
from orbit_ros.nao import house
from orbit_ros.nao import home_dock as hd
from orbit_ros.nao.humanoid import HumanoidSession
from house_views_live import shoot

out = os.path.join(ROOT, "results_experiments", "charging_cycle_" + time.strftime("%Y%m%dT%H%M%SZ", time.gmtime()))
os.makedirs(out, exist_ok=True)
VIEWS = {"wide": (3.2, 1.6, 1.7, 40, 18, 1.1),        # robot, station ring and monitor together
         "monitor": (4.25, 3.45, 1.0, 0, 3, 0.8)}     # the wall monitor head-on
log, battery, summary, stages = [], [], {}, []

s = HumanoidSession(sim="webots", log_dir=False)
nao = s.nao
field = nao.sup.getFromDef("ORBIT_STATION").getField("customData")
_orig_publish = hd.HomeDock.publish
def publish(self, *args, **kwargs):
    # forwards every argument: HomeDock.stop() calls publish(phase="closed") since the 8 Dec dashboard change, and the
    # old one-argument wrapper crashed the 9 Dec run there, after all five stages, before any JSON was written (#113)
    before = field.getSFString()
    _orig_publish(self, *args, **kwargs)
    after = field.getSFString()
    if after != before: log.append({"sim_t": round(nao.sup.getTime(), 2), "customData": after, "state": self.state})
hd.HomeDock.publish = publish


def status(d):
    st = d.status(); x, y, yaw, fallen = nao.pose()
    return {"sim_t": round(nao.sup.getTime(), 2), "state": st.get("state"), "battery_pct": st.get("battery_pct"),
            "docked": st.get("docked"), "offset_m": st.get("offset_m"),
            "pose": {"x": round(x, 3), "y": round(y, 3), "yaw_deg": round(yaw, 1), "fallen": fallen}}


def stage(d, name):
    rec = status(d); rec["stage"] = name
    rec["images"] = shoot(s, out, VIEWS, prefix=f"{len(stages) + 1:02d}_{name}_")
    stages.append(rec); print(name, json.dumps({k: rec[k] for k in ("state", "battery_pct", "docked", "pose")}), flush=True)


def sample(d, seconds, every=3.0, tag=""):
    t0 = time.monotonic()
    while time.monotonic() - t0 < seconds:
        r = status(d); r["phase"] = tag; battery.append(r); time.sleep(every)


s.load_scene("living_room")                       # the scene start is the parking pose on the ring
d = s.enable_home_dock(auto_return=False, start_level=40.0)
t0 = time.monotonic()
while d.state != "charging" and time.monotonic() - t0 < 30: time.sleep(0.3)
stage(d, "docked_charging")
sample(d, 30, tag="docked")                       # battery should rise at the modelled charge rate
stage(d, "charged_more")

r = s.robot_call("walk_forward", {"steps": 2})    # leave the ring
summary["departure"] = {"status": r["status"], "message": r.get("message")}
sample(d, 6, tag="away")
stage(d, "departed_not_charging")

r = s.robot_call("go_to_station", {})
summary["return"] = {"status": r["status"], "message": r.get("message")}
t0 = time.monotonic()
while d.state != "charging" and time.monotonic() - t0 < 60: time.sleep(0.3)
stage(d, "redocked_charging")
sample(d, 20, tag="redocked")
stage(d, "recharging")
d.stop()

rise = [b for b in battery if b["phase"] == "docked"]
summary.update({"stages": stages, "phases_seen": sorted({e["customData"].split("|")[0] for e in log}),
                "battery_rise_docked_pct": round(rise[-1]["battery_pct"] - rise[0]["battery_pct"], 2) if len(rise) > 1 else None,
                "sim_s_docked_window": round(rise[-1]["sim_t"] - rise[0]["sim_t"], 2) if len(rise) > 1 else None,
                "model_charge_rate_pct_per_sim_s": hd.CHARGE_PER_S,
                "station": house.HOME_STATION})
json.dump(battery, open(os.path.join(out, "battery.json"), "w"), indent=1)
json.dump(log, open(os.path.join(out, "publish_log.json"), "w"), indent=1)
json.dump(summary, open(os.path.join(out, "summary.json"), "w"), indent=1, default=str)
print(json.dumps({k: summary[k] for k in ("departure", "return", "phases_seen", "battery_rise_docked_pct",
                                          "sim_s_docked_window")}, default=str), flush=True)
print(out, flush=True)
