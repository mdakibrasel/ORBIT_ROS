"""Live search for a way to get the Webots NAO up from lying on its back (fix log #20).

Two families of whole-body motions are tried, each starting from the real lie_down tool on open floor:
  roll    roll from the back onto the front; the verified StandUpFromFront clip then finishes (stand_up tool)
  situp   swing the legs up and down with the arms to reach the crouch; stand_from_sit then finishes
Every trial: load_scene, setup placement on open floor (2.6, 2.9) facing west, lie_down (tool), candidate motion, 1.8 s settle, measured
posture; if the robot is on its front or sitting, the real stand_up tool is called and its measured result recorded.
Joint targets are clamped to the motor limits; a target too fast for a motor is slowed. Nothing is teleported during a
trial (load_scene is the reset between trials). Prints and appends one JSON line per trial.

    python tools/live/getup_back_search.py OUT.jsonl [max_trials] [family: both|roll|situp|legsdrop|bridge|legsdrop_rock|pivot] [only: e.g. 3,4,5,6,7]
"""
import itertools, json, os, sys
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
from orbit_ros.nao.humanoid import HumanoidSession
from orbit_ros.nao.motion_library import Routine, merge, arm, LIE_BACK, SQUAT, STAND, mirror, both

FRONT = merge({f"{s}HipYawPitch": 0.0 for s in "LR"},
              {f"{s}{j}": 0.0 for s in "LR" for j in ("HipRoll", "HipPitch", "KneePitch", "AnklePitch", "AnkleRoll")},
              arm("L", 1.5, 0.43, -0.08, -0.02), arm("R", 1.5, 0.43, -0.08, -0.02), {"HeadYaw": 0.0, "HeadPitch": 0.0})


def start_error(lie_status, posture):
    """Why a trial may not start (None = valid start). A trial starts only from the real lie_down tool: on 9 Dec
    (pivot trial n=3) lie_down was vetoed but the robot had already fallen onto its back during the setup placement,
    and the posture-only check let a fall count as a lie_down start."""
    if lie_status != "ok":
        return "lie_down not ok (robot did not lie down by the tool)"
    if posture != "lying_back":
        return "did not start on the back"
    return None


def needs_joint_reset(posture):
    """Fix log #130: load_scene only teleports the body (set_pose + resetPhysics); the motors keep the last get-up frame.
    After a trial that ended off its feet, the next reset stood the robot upright with bent/spread get-up legs: on 9 Dec
    the reset pose drifted (5.45 -> 5.567 m, yaw 180 -> 176 / 194 deg) and pivot trial n=3 fell during setup. Any body
    that is not standing gets its joints driven to STAND (while still lying, real motion) before the reset."""
    return posture != "standing"


def joints_to_stand(nao, frames_cls=Routine):
    """Drive every joint to the walk-ready STAND targets while lying (no balance guard), slowing it if a motor is too
    fast. Returns the play status (or 'not_executed')."""
    frames = [(2.0, STAND)]
    for _ in range(6):
        try:
            res = nao.play_routine(frames_cls("reset_to_stand_joints", "any", "any", frames, blend="segment",
                                              balance=False, lying=True), lambda: False)
            return res.get("status")
        except ValueError as e:
            if "velocity" not in str(e): return "rejected"
            frames = [(frames[0][0] * 1.5, STAND)]
    return "not_executed"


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


def legsdrop_frames(p):
    """8 Dec (#78): both legs raised toward vertical, then tipped to the robot's right with hip roll and hip yaw-pitch
    while the right arm goes overhead (out from under the body) and the left arm swings across the chest; the legs come
    down on that side. Both legs move about 2 kg, much more than the one leg (52 degrees) or the arms of the 5 Dec rolls.
    'rock' > 0 swings the raised legs left-right that many times first, to build up a roll."""
    up = merge(LIE_BACK, both(HipPitch=-p["leg_up"], KneePitch=0.1, AnklePitch=0.0, HipRoll=0.0, AnkleRoll=0.0),
               arm("R", -1.6, -0.3, 0.0, -0.05), arm("L", 0.0, 0.3, -1.0, -0.3), {"HeadYaw": 0.0, "HeadPitch": 0.0})
    tip = merge(up, {"LHipRoll": -0.37, "RHipRoll": -0.75, "LHipYawPitch": p["hyp"], "RHipYawPitch": p["hyp"],
                     "LHipPitch": -p["leg_up"] + 0.3, "RHipPitch": -p["leg_up"] + 0.3},
                arm("L", 0.4, -0.3, -1.6, -1.4), {"HeadYaw": -1.5})
    other = merge(up, {"LHipRoll": 0.75, "RHipRoll": 0.37}, {"HeadYaw": 1.0})
    down = merge(tip, both(HipPitch=-0.6, KneePitch=0.8, AnklePitch=-0.3), {"LHipRoll": -0.37, "RHipRoll": -0.75})
    frames = [(1.0, up)]
    for _ in range(p.get("rock", 0)):
        frames += [(p["t_drop"], other), (p["t_drop"], tip)]
    frames += [(p["t_drop"], tip), (0.5, tip), (0.6, down), (1.2, FRONT)]
    return [(t, mirrored(f)) for t, f in frames] if p["side"] == "left" else frames


def bridge_frames(p):
    """9 Dec: floor push with the legs (hip/knee 10-15 N m, 3x the arms). Knees bent, feet flat near the hips; then the
    left leg extends against the floor (lifting the left hip), the right leg crosses over to the right with hip roll and
    hip yaw-pitch, the left arm swings across the chest and the head turns into the roll. Every earlier family moved the
    limbs through the air (roll, situp, legsdrop: 0 of 24 left the back); this one pushes on the floor."""
    tuck = merge(LIE_BACK, both(HipPitch=-p["hip"], KneePitch=p["knee"], AnklePitch=-0.6, HipRoll=0.0, AnkleRoll=0.0),
                 arm("R", -1.6, -0.3, 0.0, -0.05), arm("L", 0.0, 0.3, -1.0, -0.3), {"HeadYaw": 0.0, "HeadPitch": 0.0})
    push = merge(tuck, {"LHipPitch": 0.3, "LKneePitch": 0.0, "LAnklePitch": 0.5, "LHipRoll": -0.37,
                        "RHipRoll": -0.75, "LHipYawPitch": p["hyp"], "RHipYawPitch": p["hyp"]},
                 arm("L", 0.4, -0.3, -1.6, -1.4), {"HeadYaw": -1.5})
    frames = [(1.0, tuck), (p["t_push"], push), (0.6, push), (1.2, FRONT)]
    return [(t, mirrored(f)) for t, f in frames] if p["side"] == "left" else frames


def pivot_frames(p):
    """9 Dec, after Reichenberg and Laue, "Stand Up, NAO!" (B-Human, arXiv 2510.02129): their back stand-up puts the arms
    behind the back and moves the legs up and forward, so the torso tilts upright with the arms as the tilting point;
    once upright the legs spread. The arms are props held in position, not pushers, so their 4-5 N m torque limit (the
    reason the situp family failed) is not what has to lift the torso: the legs' weight swinging forward does. No B-Human
    keyframes are public for this motion; the poses here are this project's own. Ends sitting; stand_up then finishes."""
    head = {"HeadYaw": 0.0, "HeadPitch": 0.5}                               # chin toward the chest
    props = merge(arm("L", p["sp"], 0.3, 0.0, -0.05), arm("R", p["sp"], 0.3, 0.0, -0.05))   # arm() mirrors R
    lie = merge(LIE_BACK, props, head)
    legs_up = merge(lie, both(HipPitch=-1.53, KneePitch=0.0, AnklePitch=0.0, HipRoll=0.0, AnkleRoll=0.0))
    swing = merge(legs_up, both(HipPitch=-p["hip_end"], KneePitch=0.0, AnklePitch=0.0, AnkleRoll=0.0),
                  {"LHipRoll": p["spread"], "RHipRoll": -p["spread"]})
    return [(1.0, lie), (1.0, legs_up), (0.5, legs_up), (p["t_swing"], swing), (1.0, swing)]


# hip_end 0.2: the legs swing from vertical almost to the floor, so their momentum tips the torso over the arm props;
# 1.0: a short swing for comparison (the first grid stopped at 1.0-1.4 rad, a 0.1-0.5 rad drop with little momentum)
PIVOT_GRID = {"sp": [1.8, 2.08], "hip_end": [0.2, 1.0], "t_swing": [0.3, 0.5], "spread": [0.3]}

BRIDGE_GRID = {"side": ["right", "left"], "hip": [0.9, 1.3], "knee": [1.8], "hyp": [-0.6], "t_push": [0.3, 0.45]}

LEGSDROP_GRID ={"side": ["right", "left"], "leg_up": [1.2, 1.5], "hyp": [-0.6, -1.0], "t_drop": [0.35], "rock": [0, 2]}

ROLL_GRID = {"side": ["right", "left"], "l_hip": [0.9, 1.3], "l_knee": [1.6, 2.1], "push": [0.0, 0.8],
             "r_hip": [0.0, 0.6], "hyp": [0.0, -0.6], "t_throw": [0.35]}
SITUP_GRID = {"leg_up": [1.2, 1.5], "hip_down": [1.0, 1.5], "knee_down": [1.0, 2.0], "arm_fwd": [0.3, 1.0], "t_whip": [0.3, 0.5]}


def slow_short_segments(frames, step=0.05, below=0.8):
    """Every segment shorter than `below` seconds made `step` seconds longer; longer segments and the poses unchanged.
    Used when a frame list is rejected as too fast for a motor (fix log #114): the rejection names the joint, not the
    segment, so every fast segment is slowed, not only the first."""
    return [(t + step, f) if t < below else (t, f) for t, f in frames]


def combos(grid):
    keys = list(grid)
    return [dict(zip(keys, v)) for v in itertools.product(*(grid[k] for k in keys))]


def select_trials(trials, only=None):
    """[(n, family, params)] with n = the trial's index in the full grid. `only` ("3,4,5") keeps those indices, so a
    targeted rerun repeats only the invalid / unrun trials and its rows keep the grid numbering (no full reruns)."""
    numbered = [(n, fam, p) for n, (fam, p) in enumerate(trials)]
    if not only: return numbered
    keep = {int(k) for k in str(only).split(",") if k.strip()}
    unknown = keep - {n for n, _, _ in numbered}
    if unknown: raise ValueError(f"trial indices {sorted(unknown)} are not in this family's grid (0-{len(numbered) - 1})")
    return [t for t in numbered if t[0] in keep]


def main():
    out_path = sys.argv[1]
    max_trials = int(sys.argv[2]) if len(sys.argv) > 2 else 200
    family = sys.argv[3] if len(sys.argv) > 3 else "both"
    trials = []
    if family in ("both", "roll"): trials += [("roll", p) for p in combos(ROLL_GRID)]
    if family in ("both", "situp"): trials += [("situp", p) for p in combos(SITUP_GRID)]
    if family == "legsdrop":
        # one side first, then the mirror: a short run still sees both directions
        g = combos(LEGSDROP_GRID); trials += [("legsdrop", q) for q in g if q["side"] == "right"]
        trials = [x for pair in itertools.zip_longest(trials, [("legsdrop", q) for q in g if q["side"] == "left"]) for x in pair if x]
    if family == "bridge":
        trials += [("bridge", p) for p in combos(BRIDGE_GRID)]
    if family == "pivot":                      # arms behind the back as the tilting point (B-Human principle)
        trials += [("pivot", p) for p in combos(PIVOT_GRID)]
    if family == "legsdrop_rock":              # the 8 rocking trials of 8 Dec that never executed (fix log #114)
        trials += [("legsdrop", p) for p in combos(LEGSDROP_GRID) if p["rock"] > 0]
    if family == "both":                       # interleave so a short run samples both families
        r = [t for t in trials if t[0] == "roll"]; u = [t for t in trials if t[0] == "situp"]
        trials = [x for pair in itertools.zip_longest(r, u) for x in pair if x]
    trials = select_trials(trials[:max_trials], sys.argv[4] if len(sys.argv) > 4 else None)
    s = HumanoidSession(sim="webots", log_dir=False)
    sup = s.nao.sup
    limits, torques = {}, {}
    for name in set().union(LIE_BACK, FRONT, SQUAT, pivot_frames(combos(PIVOT_GRID)[0])[-1][1]):
        m = sup.getDevice(name)
        if m: limits[name] = (m.getMinPosition(), m.getMaxPosition()); torques[name] = round(m.getMaxTorque(), 3)
    with open(out_path, "a", encoding="utf-8") as fh:
        fh.write(json.dumps({"motor_max_torque_Nm": torques}) + "\n")
        for n, fam, p in trials:
            sup.simulationSetMode(sup.SIMULATION_MODE_REAL_TIME)
            reset_joints = None
            if needs_joint_reset(s.nao.measured_posture()):
                reset_joints = joints_to_stand(s.nao)       # fix log #130: no upright teleport with get-up legs
            s.load_scene("living_room")
            sup.simulationSetMode(sup.SIMULATION_MODE_FAST)
            # trial setup (as load_scene does): stand the robot on open living-room floor, where lie_down's space check
            # passes with 0.3 m to spare. Everything after this line is real motion.
            s.nao.set_pose(2.6, 2.9, 180.0); s.nao.step(30)
            walk = {"status": "ok" if s.nao.measured_posture() == "standing" else "not standing"}
            setup = {"reset_joints": reset_joints, "setup_posture": walk["status"]}
            lie = s.robot_call("lie_down", {"experimental": True})
            err = start_error(lie.get("status"), s.nao.measured_posture())
            if err:
                row = {"n": n, "family": fam, "p": p, "error": err, **setup,
                       "walk": walk.get("status"), "lie": lie.get("status"), "lie_msg": str(lie.get("message"))[:120]}
                fh.write(json.dumps(row) + "\n"); fh.flush(); print(json.dumps(row), flush=True); continue
            frames = (roll_frames(p) if fam == "roll" else legsdrop_frames(p) if fam == "legsdrop"
                      else bridge_frames(p) if fam == "bridge" else pivot_frames(p) if fam == "pivot"
                      else situp_frames(p))
            frames = [(t, {k: max(limits[k][0] + 1e-3, min(limits[k][1] - 1e-3, v)) if k in limits else v
                           for k, v in f.items()}) for t, f in frames]
            # Too fast for a motor: slow EVERY short segment a little and try again (fix log #114). The old loop slowed
            # only frames[1]; in the rocking trials the too-fast segments were the later swings, so all retries failed,
            # nothing moved, and the trial was written with motion null as if it had been tried.
            res, tries, last_error = None, 0, None
            while tries < 12:
                try:
                    res = s.nao.play_routine(Routine("getup_search", "lying_back", "any", frames, blend="segment",
                                                     balance=False, lying=True), lambda: False)
                    break
                except ValueError as e:
                    if "velocity" not in str(e): res = {"status": "rejected", "message": str(e)}; break
                    last_error = str(e)
                    frames = slow_short_segments(frames); tries += 1
            if res is None:
                res = {"status": "not_executed", "message": f"still too fast after {tries} slow-downs: {last_error}"}
            s.nao.step(90)
            after = s.nao.measured_posture()
            row = {"n": n, "family": fam, "p": p, **setup, "fast_s": round(frames[1][0], 2), "motion": res.get("status"),
                   "executed": res.get("status") == "ok", "durations_s": [round(t, 2) for t, _ in frames],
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
