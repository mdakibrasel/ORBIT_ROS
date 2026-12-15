"""Experiment SETUP between live tests (never during one): load the scene and put every chocolate box back at its
world-file home, upright (tools/live/_box_setup.py). Prints and saves what was moved, so the setup is on record.

    python tools/live/reset_boxes_live.py   -> results_experiments/box_reset_<stamp>.json
"""
import json, os, sys, time
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT); os.chdir(ROOT)
from orbit_ros.nao.humanoid import HumanoidSession
from tools.live._box_setup import reset_boxes_to_home

if __name__ == "__main__":
    from orbit_mcp_server import _WebotsControllerLock
    lock = _WebotsControllerLock().acquire()
    try:
        s = HumanoidSession(sim="webots", log_dir=False)
        s.load_scene("living_room")
        changed = reset_boxes_to_home(s)
        out = os.path.join("results_experiments", f"box_reset_{time.strftime('%Y%m%dT%H%M%SZ', time.gmtime())}.json")
        json.dump({"purpose": "setup before the final verification runs", "moved_to_home": changed}, open(out, "w"), indent=1)
        print("SETUP reset", len(changed), "boxes moved to home;", out, flush=True)
    finally:
        lock.release()
