"""Full-house screenshots for the thesis: a straight-down view of all four rooms and two angled bird's-eye views
(unedited Supervisor.exportImage, overlays on), each taken only once the Viewpoint really stands at the requested pose.
By default the living-room scene is loaded first (NAO on its station, boxes on their own tables); --no-load-scene
photographs the house as it stands. The measured robot pose is recorded next to the images.

    python tools/live/house_overview_live.py [--tag name]

Writes results_experiments/house_overview_<tag>_<stamp>/*.png and summary.json.
"""
import argparse, json, os, sys, time
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT); sys.path.insert(0, os.path.join(ROOT, "tools", "live"))
from house_views_live import shoot

VIEWS = {   # name: (x, y, z, yaw deg, pitch deg down, field of view rad)
    "house_top_down": (5.0, 4.0, 15.5, 90, 90, 0.785),          # +y (north) up the image, all four rooms
    "house_bird_eye_southwest": (-1.6, -3.2, 8.5, 47, 40, 0.95),  # living room and kitchen in front
    "house_bird_eye_southeast": (11.6, -3.2, 8.5, 133, 40, 0.95),  # bedroom and bathroom in front
}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tag", default="thesis")
    ap.add_argument("--no-load-scene", dest="load_scene", action="store_false")
    a = ap.parse_args()
    stamp = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime())
    out = os.path.join(ROOT, "results_experiments", f"house_overview_{a.tag}_{stamp}")
    os.makedirs(out, exist_ok=True)
    from orbit_ros.nao.humanoid import HumanoidSession
    s = HumanoidSession(sim="webots", log_dir=False)
    if a.load_scene:
        s.load_scene("living_room")        # the standard start: NAO on its station, every box on its own table
    x, y, yaw, fallen = s.nao.pose()
    done = shoot(s, out, VIEWS)
    summary = {"tag": a.tag, "started_utc": stamp, "views": done,
               "robot_pose": {"x": round(x, 3), "y": round(y, 3), "yaw_deg": round(yaw, 1), "fallen": fallen},
               "scene_loaded": a.load_scene, "note": "images are unedited Supervisor exports; box positions are recorded by "
                       "box_state_evidence_live.py run just before"}
    with open(os.path.join(out, "summary.json"), "w", encoding="utf-8") as fh:
        json.dump(summary, fh, indent=1)
    print(json.dumps({"views": done, "robot_pose": summary["robot_pose"]}), "->", out, flush=True)


if __name__ == "__main__":
    main()
