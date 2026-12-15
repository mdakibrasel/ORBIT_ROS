"""Live check of the home station: NAO starts docked in the saved world, charges, takes a task, leaves, finishes,
walks home by itself and charges again. Every customData line the dock publishes is recorded with the simulated time,
and the wall monitor is photographed (Supervisor.exportImage of the 3D view, overlays on) at each stage.

    python tools/live/station_cycle_live.py            # Webots running orbit_house.wbt (WEBOTS_CONTROLLER_URL to override)

Output: results_experiments/station_cycle_<stamp>/ (summary.json, publish_log.json, *.png)
"""
import json, math, os, sys, time
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT); sys.path.insert(0, os.path.join(ROOT, "tools", "live"))
from orbit_ros.nao import house
from orbit_ros.nao import home_dock as hd
from orbit_ros.nao.humanoid import HumanoidSession
from house_views_live import shoot

out = os.path.join(ROOT, "results_experiments", "station_cycle_" + time.strftime("%Y%m%dT%H%M%SZ", time.gmtime()))
os.makedirs(out, exist_ok=True)
VIEW = {"monitor": (4.25, 3.45, 1.0, 0, 3, 0.8)}
log, summary = [], {}

s = HumanoidSession(sim="webots", log_dir=False)
nao = s.nao
x, y, yaw, fallen = nao.pose()
px, py = house.HOME_STATION["park"]
summary["world_start_pose"] = {"x": round(x, 3), "y": round(y, 3), "yaw": round(yaw, 1), "fallen": fallen,
                               "dist_to_park_m": round(math.dist((x, y), (px, py)), 3),
                               "z": round(nao.node.getPosition()[2], 4)}
print("world start", summary["world_start_pose"], flush=True)

field = nao.sup.getFromDef("ORBIT_STATION").getField("customData")
_orig_publish = hd.HomeDock.publish
def publish(self, *args, **kwargs):
    # forwards every argument: HomeDock.stop() calls publish(phase="closed") (fix log #113)
    before = field.getSFString()
    _orig_publish(self, *args, **kwargs)
    after = field.getSFString()
    if after != before: log.append({"sim_t": round(nao.sup.getTime(), 2), "customData": after, "state": self.state})
hd.HomeDock.publish = publish

s.load_scene("living_room")             # setup: the scene start is now the parking pose on the ring
x, y, yaw, _ = nao.pose()
summary["scene_start_pose"] = {"x": round(x, 3), "y": round(y, 3), "yaw": round(yaw, 1),
                               "dist_to_park_m": round(math.dist((x, y), (px, py)), 3)}
d = s.enable_home_dock(idle_return_s=4, start_level=62.0)
t0 = time.monotonic()
while d.state != "charging" and time.monotonic() - t0 < 30: time.sleep(0.3)
time.sleep(5)
summary["docked_at_start"] = d.state
summary["status_charging"] = d.status()
shoot(s, out, VIEW, prefix="01_charging_")

r = s.robot_call("go_to_room", {"room": "kitchen"})
summary["task"] = {"status": r["status"], "message": r.get("message")}
print("go_to_room", r["status"], r.get("message"), flush=True)
shoot(s, out, VIEW, prefix="02_task_done_")
time.sleep(1)
t0 = time.monotonic()                   # idle: the dock walks the robot home, then it charges again
while d.state != "charging" and time.monotonic() - t0 < 240: time.sleep(0.5)
time.sleep(4)
summary["returned_and_charging"] = d.state == "charging"
summary["status_end"] = d.status()
shoot(s, out, VIEW, prefix="03_charging_again_")
d.stop()
summary["phases_seen"] = sorted({e["customData"].split("|")[0] for e in log})
json.dump(log, open(os.path.join(out, "publish_log.json"), "w"), indent=1)
json.dump(summary, open(os.path.join(out, "summary.json"), "w"), indent=1, default=str)
print(json.dumps({k: summary[k] for k in ("world_start_pose", "scene_start_pose", "docked_at_start", "task",
                                          "returned_and_charging", "phases_seen")}, indent=1, default=str), flush=True)
print(out, flush=True)
