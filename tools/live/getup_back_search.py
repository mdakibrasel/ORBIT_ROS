"""Live search for a way to get the Webots NAO up from lying on its back (fix log #20).

Two families of whole-body motions are tried, each starting from the real lie_down tool on open floor:
  roll    roll from the back onto the front; the verified StandUpFromFront clip then finishes (stand_up tool)
  situp   swing the legs up and down with the arms to reach the crouch; stand_from_sit then finishes
Every trial: load_scene, setup placement on open floor (2.6, 2.9) facing west, lie_down (tool), candidate motion, 1.8 s settle, measured
posture; if the robot is on its front or sitting, the real stand_up tool is called and its measured result recorded.
Joint targets are clamped to the motor limits; a target too fast for a motor is slowed. Nothing is teleported during a
trial (load_scene is the reset between trials). Prints and appends one JSON line per trial.

    python tools/live/getup_back_search.py OUT.jsonl [max_trials] [family]
"""
import itertools, json, os, sys
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
from orbit_ros.nao.humanoid import HumanoidSession
from orbit_ros.nao.motion_library import Routine, merge, arm, LIE_BACK, SQUAT, mirror, both

FRONT = merge({f"{s}HipYawPitch": 0.0 for s in "LR"},
              {f"{s}{j}": 0.0 for s in "LR" for j in ("HipRoll", "HipPitch", "KneePitch", "AnklePitch", "AnkleRoll")},
              arm("L", 1.5, 0.43, -0.08, -0.02), arm("R", 1.5, 0.43, -0.08, -0.02), {"HeadYaw": 0.0, "HeadPitch": 0.0})


def mirrored(pose):
    out = {}
    for name, v in pose.items():
        if name.startswith("Head"):
            out[name] = -v if name == "HeadYaw" else v
        elif name.endswith("HipYawPitch"):
            out[("R" if name[0] == "L" else "L") + name[1:]] = v
        else:
            other, sign = mirror(name)
            out[other] = sign * v
    return out


def roll_frames(p):
    """Roll to the robot's right (left side comes up and over); mirrored for 'left'."""
    gather = merge(LIE_BACK, arm("R", -1.5, -0.3, 0.0, -0.05), arm("L", 0.0, 0.6, -1.0, -0.2),
                   {"HeadYaw": 0.0, "HeadPitch": 0.0, "LHipPitch": -p["l_hip"], "LKneePitch": p["l_knee"],
                    "LAnklePitch": -0.4, "LHipRoll": 0.15, "RHipPitch": -p["r_hip"], "RKneePitch": 0.0, "RAnklePitch": 0.0})
    throw = merge(gather, arm("L", 0.6, -0.3, -1.6, -1.2),
                  {"HeadYaw": -1.6, "LHipRoll": -0.37, "LHipPitch": -p["l_hip"] + p["push"], "LKneePitch": p["l_knee"] - 0.3,
                   "RHipRoll": -0.6, "LHipYawPitch": p["hyp"], "RHipYawPitch": p["hyp"]})
    frames = [(1.0, gather), (p["t_throw"], throw), (0.6, throw), (1.2, FRONT)]
    return [(t, mirrored(f)) for t, f in frames] if p["side"] == "left" else frames


def situp_frames(p):
    """Legs up with arms overhead, then legs whipped down while the arms swing forward, folding into the crouch."""
    up = merge(LIE_BACK, both(HipPitch=-p["leg_up"], KneePitch=0.2, AnklePitch=0.0, HipRoll=0.0, AnkleRoll=0.0),
               arm("L", -1.4, 0.2, -1.2, -0.1), arm("R", -1.4, 0.2, -1.2, -0.1), {"HeadPitch": 0.5, "HeadYaw": 0.0})
    whip = merge(both(HipPitch=-p["hip_down"], KneePitch=p["knee_down"], AnklePitch=0.3, HipRoll=0.0, AnkleRoll=0.0),
                 arm("L", p["arm_fwd"], 0.2, -1.2, -0.1), arm("R", p["arm_fwd"], 0.2, -1.2, -0.1), {"HeadPitch": 0.5, "HeadYaw": 0.0})
    return [(1.0, up), (p["t_whip"], whip), (1.2, SQUAT)]


ROLL_GRID = {"side": ["right", "left"], "l_hip": [0.9, 1.3], "l_knee": [1.6, 2.1], "push": [0.0, 0.8],
             "r_hip": [0.0, 0.6], "hyp": [0.0, -0.6], "t_throw": [0.35]}
SITUP_GRID = {"leg_up": [1.2, 1.5], "hip_down": [1.0, 1.5], "knee_down": [1.0, 2.0], "arm_fwd": [0.3, 1.0], "t_whip": [0.3, 0.5]}


def combos(grid):
    keys = list(grid)
    return [dict(zip(keys, v)) for v in itertools.product(*(grid[k] for k in keys))]


def main():
    out_path = sys.argv[1]
    max_trials = int(sys.argv[2]) if len(sys.argv) > 2 else 200
    family = sys.argv[3] if len(sys.argv) > 3 else "both"
    trials = []
    if family in ("both", "roll"): trials += [("roll", p) for p in combos(ROLL_GRID)]
    if family in ("both", "situp"): trials += [("situp", p) for p in combos(SITUP_GRID)]
    if family == "both":                       # interleave so a short run samples both families
        r = [t for t in trials if t[0] == "roll"]; u = [t for t in trials if t[0] == "situp"]
        trials = [x for pair in itertools.zip_longest(r, u) for x in pair if x]
    trials = trials[:max_trials]
    s = HumanoidSession(sim="webots", log_dir=False)
    sup = s.nao.sup
    limits, torques = {}, {}
    for name in set().union(LIE_BACK, FRONT, SQUAT):
        m = sup.getDevice(name)
        if m: limits[name] = (m.getMinPosition(), m.getMaxPosition()); torques[name] = round(m.getMaxTorque(), 3)
    with open(out_path, "a", encoding="utf-8") as fh:
        fh.write(json.dumps({"motor_max_torque_Nm": torques}) + "\n")
        for n, (fam, p) in enumerate(trials):
            sup.simulationSetMode(sup.SIMULATION_MODE_REAL_TIME)
            s.load_scene("living_room")
            sup.simulationSetMode(sup.SIMULATION_MODE_FAST)
            # trial setup (as load_scene does): stand the robot on open living-room floor, where lie_down's space check
            # passes with 0.3 m to spare. Everything after this line is real motion.
            s.nao.set_pose(2.6, 2.9, 180.0); s.nao.step(30)
            walk = {"status": "ok" if s.nao.measured_posture() == "standing" else "not standing"}
            lie = s.robot_call("lie_down", {"experimental": True})
            if s.nao.measured_posture() != "lying_back":
                row = {"n": n, "family": fam, "p": p, "error": "did not start on the back",
                       "walk": walk.get("status"), "lie": lie.get("status"), "lie_msg": str(lie.get("message"))[:120]}
                fh.write(json.dumps(row) + "\n"); fh.flush(); print(json.dumps(row), flush=True); continue
            frames = roll_frames(p) if fam == "roll" else situp_frames(p)
            frames = [(t, {k: max(limits[k][0] + 1e-3, min(limits[k][1] - 1e-3, v)) if k in limits else v
                           for k, v in f.items()}) for t, f in frames]
            res, tries = None, 0
            while tries < 6:
                try:
                    res = s.nao.play_routine(Routine("getup_search", "lying_back", "any", frames, blend="segment",
                                                     balance=False, lying=True), lambda: False)
                    break
                except ValueError as e:                     # too fast for a motor: slow the fast segment a little
                    if "velocity" not in str(e): res = {"status": "rejected", "message": str(e)}; break
                    frames[1] = (frames[1][0] + 0.1, frames[1][1]); tries += 1
            s.nao.step(90)
            after = s.nao.measured_posture()
            row = {"n": n, "family": fam, "p": p, "fast_s": round(frames[1][0], 2), "motion": (res or {}).get("status"),
                   "after_motion": after, "up_z": round(s.nao.body_axes()[0], 2), "fwd_z": round(s.nao.body_axes()[1], 2)}
            if after in ("lying_front", "sitting"):
                su = s.robot_call("stand_up", {})
                s.nao.step(50)
                row.update({"stand_up": su.get("status"), "stand_up_msg": str(su.get("message"))[:120],
                            "final_posture": s.nao.measured_posture(), "final_fallen": s._pose()["fallen"]})
            fh.write(json.dumps(row) + "\n"); fh.flush()
            print(json.dumps(row), flush=True)
    sup.simulationSetMode(sup.SIMULATION_MODE_REAL_TIME)


if __name__ == "__main__":
    main()
