"""Live diagnosis for the blue box dropped on the bedroom floor (8 Dec 2026, fix log #102). Moves no box.

    python tools/live/drop_diagnosis_live.py

Part A, the sonar stop that left the box in the hand. box_routes4 route 2 -> 4 stopped at the robot pose (8.124, 3.608)
heading 16.1 deg with "unknown obstacle (sonar) at (8.82, 3.82)": an echo about 0.63 m ahead where the map has open
floor. The robot is placed at that pose (experiment setup: the robot only) and both chest sonars are read for 2 s each
  arms_down       the natural standing posture
  carry_pose      the right arm forward in the sideways-pinch carry pose, fingers closed (no box)
  carry_lowered   the same arm 0.3 rad lower
so we see whether the robot's own arm (and so a held box) answers the sonar.
Part B, can the hand reach a box on the floor at all? The right grasp centre's lowest height is measured with the arm
hanging straight down, standing and after sit_down (NAO's crouch), and compared with a floor box's grasp height
(0.0125 m centre + 0.024 m pinch offset).
Output: results_experiments/drop_diagnosis_<stamp>/summary.json
"""
import json, math, os, sys, time
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT); os.chdir(ROOT)
OUT = os.path.join(ROOT, "results_experiments", "drop_diagnosis_" + time.strftime("%Y%m%dT%H%M%SZ", time.gmtime()))
os.makedirs(OUT, exist_ok=True)

from orbit_ros.nao.humanoid import HumanoidSession
from orbit_ros.nao.reach_kinematics import PINCH_NOMINAL, ARM_JOINTS
from orbit_ros.nao import house

s = HumanoidSession(sim="webots", log_dir=False, memory=False)
nao = s.nao
R = {"incident_pose": [8.124, 3.608, 16.1], "echo_reported_at": [8.82, 3.82], "sonar": {}, "reach": {}}
never = lambda: False


def read_sonar(seconds=2.0):
    vals = {d.getName(): [] for d in nao.sonars}
    n = max(1, int(seconds * 1000 / nao.dt))
    for _ in range(n):
        nao.step(1)
        for d in nao.sonars: vals[d.getName()].append(round(d.getValue(), 3))
    return {k: {"min": min(v), "median": sorted(v)[len(v) // 2], "max": max(v), "n": len(v)} for k, v in vals.items()}


def arm(target, fingers=None, duration=1.2):
    """Move in steps of <= 0.3 rad from the measured angles (move_joints refuses > 0.35 rad per call; the first run of
    this script, 2026-12-08 20:00, stopped there after part A's arms_down reading)."""
    t = dict(zip(ARM_JOINTS, target))
    if fingers is not None: t.update({f"RPhalanx{i}": fingers for i in range(1, 9)})
    now = {}
    for n in t:
        sen = nao.sup.getDevice(n).getPositionSensor(); sen.enable(nao.dt); now[n] = sen.getValue()
    nao.step(2)
    now = {n: nao.sup.getDevice(n).getPositionSensor().getValue() for n in t}
    k = max(1, math.ceil(max(abs(t[n] - now[n]) for n in t) / 0.3))
    r = None
    for i in range(1, k + 1):
        r = nao.move_joints({n: now[n] + (t[n] - now[n]) * i / k for n in t}, duration / k + 0.2, never, allow_contact_stop=True)
        if r.get("status") != "ok": break
    return r


try:
    s.load_scene("living_room")
    R["sonar_devices"] = [d.getName() for d in nao.sonars]
    # ---- part A (skipped if a box lies where the robot would be placed: the dropped box is evidence and is not touched)
    nodes = nao._named_root_nodes()
    near = [(n, [round(v, 3) for v in nodes[n].getPosition()]) for n in nodes if "chocolate_box" in n
            and math.dist(nodes[n].getPosition()[:2], (8.124, 3.608)) < 0.45]
    R["boxes_near_incident_pose"] = near
    if near:
        R["sonar"]["incident_pose"] = "skipped: a box lies within 0.45 m of the incident pose (left untouched as evidence)"
    else:
        nao.start(8.124, 3.608, 16.1); nao.step(60)
        x, y, yaw, fallen = nao.pose(); R["placed_pose"] = [round(x, 3), round(y, 3), round(yaw, 1), fallen]
        R["sonar"]["arms_down"] = read_sonar()
        R["sonar"]["arms_down_min_used_by_guard"] = nao.sonar()
        r1 = arm(PINCH_NOMINAL, fingers=0.0)
        R["sonar"]["carry_pose_move"] = r1.get("status")
        R["sonar"]["carry_pose"] = read_sonar()
        R["sonar"]["carry_pose_min_used_by_guard"] = nao.sonar()
        low = list(PINCH_NOMINAL); low[0] += 0.3
        arm(low, fingers=0.0)
        R["sonar"]["carry_lowered"] = read_sonar()
        R["sonar"]["carry_lowered_min_used_by_guard"] = nao.sonar()
        arm((1.5, -0.1, 0.0, 0.04, 0.0), fingers=1.0)
    # the same check in the open living room: (2.5, 2.5) facing -x, nothing mapped within 2 m in +-60 deg ((3.0, 2.0)
    # used before is inside the coffee table's footprint)
    nao.start(2.5, 2.5, 180.0); nao.step(60)
    R["sonar"]["open_room_arms_down"] = read_sonar()
    arm(PINCH_NOMINAL, fingers=0.0)
    R["sonar"]["open_room_carry_pose"] = read_sonar()
    arm((1.5, -0.1, 0.0, 0.04, 0.0), fingers=1.0)
    # ---- part B
    floor_grasp_z = 0.0125 + 0.024                     # a box lying on the floor: centre 0.0125 m (measured), pinch offset
    R["reach"]["floor_box_grasp_height_m"] = round(floor_grasp_z, 4)
    for posture in ("standing", "crouched"):
        if posture == "crouched":
            r = s.robot_call("sit_down", {}); R["reach"]["sit_down"] = {"status": r["status"], "message": r.get("message")}
        best = None
        for pitch in (1.2, 1.4, 1.5, 1.6, 1.7):
            arm((pitch, -0.1, 0.0, 0.04, 1.5), fingers=1.0, duration=1.0)
            z = nao._right_grasp_center()[2]
            best = z if best is None else min(best, z)
        R["reach"][posture] = {"lowest_grasp_center_z_m": round(best, 4), "torso_z_m": round(nao.node.getPosition()[2], 4),
                               "short_by_m": round(best - floor_grasp_z, 4), "fallen": nao.pose()[3]}
    arm((1.5, -0.1, 0.0, 0.04, 0.0), fingers=1.0)
    r = s.robot_call("stand_up", {}); R["reach"]["stand_up"] = {"status": r["status"], "message": r.get("message")}
    s.load_scene("living_room")
finally:
    json.dump(R, open(os.path.join(OUT, "summary.json"), "w"), indent=1, default=str)
    print(json.dumps(R, default=str), "\nOUT", OUT, flush=True)
