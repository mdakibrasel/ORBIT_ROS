"""Live check: the NAO chest LED glows when the session connects, during a command (white) and again afterwards.

    python tools/live/chest_glow_live.py

Uses the running ORBIT Webots. Reads the chest LED value from the robot's own LED device and exports a front view of the
robot for each moment. Output: results_experiments/chest_glow_<stamp>/{summary.json, *.png}
"""
import json, math, os, sys, time
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT); os.chdir(ROOT)
sys.path.insert(0, os.path.join(ROOT, "tools", "live"))
from lighting_live import rot_matrix, axis_angle
from orbit_ros.nao.humanoid import HumanoidSession, CHEST_IDLE_GLOW
from orbit_ros.nao.screenshot import capture_supervisor

OUT = os.path.join(ROOT, "results_experiments", "chest_glow_" + time.strftime("%Y%m%dT%H%M%SZ", time.gmtime()))
os.makedirs(OUT, exist_ok=True)
s = HumanoidSession(sim="webots", log_dir=False, memory=False)
s.load_scene("living_room")
nao = s.nao; sup = nao.sup
if getattr(s, "_vp", None) is not None: s._vp.hold()
vp = sup.getFromDef("ORBIT_VIEW")
pos_f, rot_f = vp.getField("position"), vp.getField("orientation")
pos0, rot0 = pos_f.getSFVec3f(), rot_f.getSFRotation()


def front(tag):
    x, y, yaw, _ = nao.pose()
    cx, cy = x + 0.9 * math.cos(math.radians(yaw)), y + 0.9 * math.sin(math.radians(yaw))
    tyaw = math.degrees(math.atan2(y - cy, x - cx)); pitch = math.degrees(math.atan2(0.75 - 0.35, 0.9))
    pos_f.setSFVec3f([cx, cy, 0.75]); rot_f.setSFRotation(axis_angle(rot_matrix(tyaw, pitch)))
    nao.step(10)
    p = os.path.join(OUT, f"{tag}.png"); capture_supervisor(sup, p); return p


R = {"expected_idle": f"0x{CHEST_IDLE_GLOW:06X}"}
try:
    R["connect"] = f"0x{nao.get_led('ChestBoard/Led'):06X}"; front("connect")
    seen = {}
    def during():
        seen["value"] = f"0x{nao.get_led('ChestBoard/Led'):06X}"; front("during_command")
        return {"status": "ok"}
    s.command_activity(during)
    R["during_command"] = seen["value"]
    R["after_command"] = f"0x{nao.get_led('ChestBoard/Led'):06X}"; front("after_command")
    R["pass"] = (R["connect"] == R["expected_idle"] == R["after_command"] and R["during_command"] == "0xFFFFFF")
finally:
    pos_f.setSFVec3f(pos0); rot_f.setSFRotation(rot0)
    if getattr(s, "_vp", None) is not None: s._vp.release()
    json.dump(R, open(os.path.join(OUT, "summary.json"), "w"), indent=1)
print(json.dumps(R), "\nOUT", OUT)
