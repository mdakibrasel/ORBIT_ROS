"""Reload the world file in the running ORBIT Webots (Supervisor.worldReload), e.g. after tools/make_house_world.py.

    python tools/live/reload_world_live.py

Attaches as the robot's extern controller, asks Webots to reload webots/worlds/orbit_house.wbt from disk and exits.
Webots restarts every internal controller (the home station's orbit_station.exe among them) and waits for the extern
robot controller again. The next session then sees the new world.
"""
import os, sys, time
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT)
from orbit_ros.nao.humanoid import HumanoidSession

s = HumanoidSession(sim="webots", log_dir=False, memory=False)
print("reloading the world at simulated t =", round(s.nao.sup.getTime(), 2), flush=True)
s.nao.sup.worldReload()
time.sleep(1.0)
os._exit(0)
