"""Whole-body motion library for the Webots NAO: dance, tai chi, sitting, lying down and getting up.

Every routine is data: keyframes of joint targets (radians) with a duration in seconds, played by WebotsNao.play_routine.
The player blends keyframes with a C1-continuous Catmull-Rom spline (no stop at every keyframe) or, for recorded dynamic
clips (getting up from the front), replays the clip at its own timing. Limits are not trusted from this file: the player
reads every motor's real position and velocity limits from the model and rejects a routine before it moves.

Postures (the session tracks them): standing -> sitting <-> lying_back; a fall can leave the robot lying_front/lying_back.
Transitions:
    standing --sit_down--> sitting --lie_down--> lying_back
    lying_back --stand_up--> (sit up) sitting --stand_up--> standing
    lying_front --stand_up--> standing     (Cyberbotics' StandUpFromFront.motion)
    standing --dance / tai_chi--> standing (whole routine on both feet, balance-monitored)

Joint sign conventions (NAO): ShoulderPitch + lowers the arm (1.5 hangs), roll/yaw joints are mirrored left/right
(see `mirror`). A leg with HipPitch = AnklePitch = -KneePitch/2 keeps the torso upright over a flat foot.
"""
from __future__ import annotations

from dataclasses import dataclass, field

MIRRORED = ("ShoulderRoll", "ElbowYaw", "ElbowRoll", "WristYaw", "HipRoll", "AnkleRoll")
HEAD = ("HeadYaw", "HeadPitch")


def mirror(joint: str) -> tuple:
    """(other side's joint name, sign): mirrored joints change sign between L and R."""
    side, part = joint[0], joint[1:]
    return ("R" if side == "L" else "L") + part, (-1.0 if part in MIRRORED else 1.0)


def both(**parts) -> dict:
    """Left-side values for joint parts -> the same pose on both sides (mirrored where needed)."""
    out = {}
    for part, value in parts.items():
        out["L" + part] = value
        other, sign = mirror("L" + part)
        out[other] = sign * value
    return out


def legs(knee, sway=0.0, hip_extra=0.0, ankle_extra=0.0) -> dict:
    """Both legs bent by `knee` with the torso upright, the pelvis shifted sideways by `sway` (rad of hip roll; + = to
    the robot's left) with both feet flat (parallel hip/ankle roll), optionally leaning (hip_extra / ankle_extra)."""
    out = {}
    for side in "LR":
        out[f"{side}HipYawPitch"] = 0.0
        out[f"{side}HipPitch"] = -knee / 2 + hip_extra
        out[f"{side}KneePitch"] = knee
        out[f"{side}AnklePitch"] = -knee / 2 + ankle_extra
        out[f"{side}HipRoll"] = sway
        out[f"{side}AnkleRoll"] = -sway
    return out


def arm(side, pitch, roll, elbow_yaw, elbow_roll, wrist=0.0) -> dict:
    """One arm in LEFT-arm convention; mirrored automatically for the right arm."""
    values = {"ShoulderPitch": pitch, "ShoulderRoll": roll, "ElbowYaw": elbow_yaw, "ElbowRoll": elbow_roll, "WristYaw": wrist}
    if side == "L": return {"L" + k: v for k, v in values.items()}
    return {"R" + k: (-v if k in MIRRORED else v) for k, v in values.items()}


def merge(*parts) -> dict:
    out = {}
    for p in parts: out.update(p)
    return out


# ------------------------------------------------------------------------------------------------------------ postures
ARMS_DOWN = merge(arm("L", 1.45, 0.15, -1.2, -0.45), arm("R", 1.45, 0.15, -1.2, -0.45))
STAND = merge(legs(1.04), ARMS_DOWN, {"HeadYaw": 0.0, "HeadPitch": 0.0})        # the walk-ready stance (Forwards.motion frame 0)
SQUAT = merge(legs(2.08), arm("L", 0.45, 0.1, -1.2, -0.35), arm("R", 0.45, 0.1, -1.2, -0.35), {"HeadYaw": 0.0, "HeadPitch": 0.2})
LIE_BACK = merge({f"{s}HipYawPitch": 0.0 for s in "LR"}, both(HipPitch=0.0, KneePitch=0.05, AnklePitch=0.0, HipRoll=0.0, AnkleRoll=0.0),
                 arm("L", 1.6, 0.25, -1.2, -0.2), arm("R", 1.6, 0.25, -1.2, -0.2), {"HeadYaw": 0.0, "HeadPitch": 0.0})


@dataclass
class Routine:
    name: str
    start: str                          # posture the routine must start from
    end: str                            # posture it leaves the robot in
    frames: list = field(default_factory=list)   # [(duration_s, {joint: angle})]; the first blends from the measured pose
    blend: str = "spline"               # "spline" (continuous) | "segment" (minimum-jerk, stops at each keyframe) | "clip"
    balance: bool = True                # monitor centre of mass / support polygon and torso tilt while it plays
    lying: bool = False                 # the torso may leave upright on purpose (sitting/lying): no fall abort
    max_tilt_deg: float = 25.0
    clip: str | None = None             # Webots .motion file for blend="clip"
    restore_start: bool = False         # end by returning every joint to its value measured before the routine


def _dance():
    up_l = merge(arm("L", -0.9, 0.55, -1.0, -0.6), arm("R", 1.2, 0.45, -1.4, -0.9))       # left arm high, right low and out
    up_r = merge(arm("L", 1.2, 0.45, -1.4, -0.9), arm("R", -0.9, 0.55, -1.0, -0.6))
    overhead_a = merge(arm("L", -1.25, 0.35, -0.4, -0.35), arm("R", -1.25, 0.35, -1.8, -1.0))
    overhead_b = merge(arm("L", -1.25, 0.35, -1.8, -1.0), arm("R", -1.25, 0.35, -0.4, -0.35))
    robot = merge(arm("L", 0.0, 1.2, -1.6, -1.45), arm("R", 0.0, 1.2, -1.6, -1.45))         # arms out, forearms up
    robot_b = merge(arm("L", 0.0, 1.2, -1.6, -0.6), arm("R", 0.0, 1.2, -1.6, -0.6))
    vee = merge(arm("L", -1.35, 0.6, -1.2, -0.1), arm("R", -1.35, 0.6, -1.2, -0.1))
    intro = merge(arm("L", 0.6, 0.15, -1.3, -1.2), arm("R", 0.6, 0.15, -1.3, -1.2))
    f = [(1.5, merge(legs(1.2), intro, {"HeadYaw": 0.0, "HeadPitch": -0.1}))]
    for _ in range(2):                                                                     # groove: sway with alternating arms
        f.append((0.65, merge(legs(1.35, sway=0.10), up_l, {"HeadYaw": 0.35, "HeadPitch": 0.05})))
        f.append((0.65, merge(legs(1.15, sway=-0.10), up_r, {"HeadYaw": -0.35, "HeadPitch": 0.05})))
    for _ in range(2):                                                                     # overhead wave with knee pulses
        f.append((0.55, merge(legs(1.45), overhead_a, {"HeadYaw": 0.0, "HeadPitch": -0.25})))
        f.append((0.55, merge(legs(1.1), overhead_b, {"HeadYaw": 0.0, "HeadPitch": -0.15})))
    for k in (1, -1, 1, -1):                                                               # robot poses, head snaps
        f.append((0.6, merge(legs(1.25, sway=0.08 * k), robot if k > 0 else robot_b, {"HeadYaw": 0.5 * k, "HeadPitch": 0.0})))
    f.append((1.0, merge(legs(1.04), vee, {"HeadYaw": 0.0, "HeadPitch": -0.3})))           # finale
    f.append((0.8, merge(legs(1.04), vee, {"HeadYaw": 0.0, "HeadPitch": -0.3})))           # hold
    return Routine("dance", "standing", "standing", f, blend="spline", restore_start=True)


ROUTINES = {
    "dance": _dance(),
    # Cyberbotics' recorded TaiChi.motion (50 s, whole body); played as a continuous spline, entered and left smoothly.
    # tilt limit 45: the recorded routine itself leans up to 42 degrees (measured live, ending upright); the
    # support-polygon check guards a real loss of balance
    "tai_chi": Routine("tai_chi", "standing", "standing", blend="spline", clip="TaiChi.motion", restore_start=True, max_tilt_deg=45.0),
    # Sitting = NAO's crouch/rest posture (knees fully bent, hips ~15 cm above the floor, feet flat). Measured live
    # (Webots R2027a): a seat on the floor is out of reach of this body -- with the torso upright the hip cannot pass about
    # -88 degrees, every floor-sit sweep either stays in the squat or tips over backwards -- so the stable crouch is the sit.
    "sit_down": Routine("sit_down", "standing", "sitting", [
        (1.6, merge(legs(1.6), arm("L", 0.9, 0.12, -1.2, -0.4), arm("R", 0.9, 0.12, -1.2, -0.4), {"HeadYaw": 0.0, "HeadPitch": 0.1})),
        (1.6, SQUAT),
    ], blend="segment", balance=True, max_tilt_deg=30.0),
    "stand_from_sit": Routine("stand_from_sit", "sitting", "standing", [
        (1.6, merge(legs(1.6), arm("L", 0.9, 0.12, -1.2, -0.4), arm("R", 0.9, 0.12, -1.2, -0.4), {"HeadYaw": 0.0, "HeadPitch": 0.1})),
        (1.8, STAND),
    ], blend="segment", balance=True, max_tilt_deg=30.0),
    # From the crouch, roll back onto the seat and lower the back (verified live: ends lying on the back, torso z 0.06 m).
    "lie_down": Routine("lie_down", "sitting", "lying_back", [
        (1.6, merge(both(HipPitch=-1.2, KneePitch=2.1, AnklePitch=-0.45, HipRoll=0.0, AnkleRoll=0.0),
                    arm("L", 0.9, 0.15, -1.2, -0.5), arm("R", 0.9, 0.15, -1.2, -0.5), {"HeadPitch": 0.3, "HeadYaw": 0.0})),
        (2.0, LIE_BACK),
    ], blend="segment", balance=False, lying=True),
    # Getting up from the back is not solved for this model yet (live: the arms cannot lift the torso); kept for the
    # stand_up attempt, whose result is checked against the measured posture.
    "sit_up": Routine("sit_up", "lying_back", "sitting", [
        (1.2, merge(LIE_BACK, arm("L", 2.0, 0.3, -1.0, -0.6), arm("R", 2.0, 0.3, -1.0, -0.6), {"HeadPitch": 0.5})),
        (1.4, merge(both(HipPitch=-1.2, KneePitch=0.3, AnklePitch=0.1, HipRoll=0.0, AnkleRoll=0.0),
                    arm("L", 2.0, 0.3, -1.0, -0.05), arm("R", 2.0, 0.3, -1.0, -0.05), {"HeadPitch": 0.5, "HeadYaw": 0.0})),
        (1.6, SQUAT),
    ], blend="segment", balance=False, lying=True),
    "stand_from_front": Routine("stand_from_front", "lying_front", "standing", blend="clip", clip="StandUpFromFront.motion",
                                balance=False, lying=True),
}

POSTURES = ("standing", "sitting", "lying_back", "lying_front")


# ------------------------------------------------------------------------------------------------- balance geometry
FOOT_HALF = (0.0735, 0.0445)            # half length / width of the NAO sole (FSR box 0.147 x 0.089 m in Nao.proto)
BODY_WEIGHT_N = 51.0                    # measured: both FSRs read 25.3 N standing still


def foot_corners(center, orientation):
    """Sole corners (x, y) from a foot node's position and 3x3 row-major orientation."""
    hx, hy = FOOT_HALF; R = orientation
    return [(center[0] + R[0] * sx * hx + R[1] * sy * hy, center[1] + R[3] * sx * hx + R[4] * sy * hy)
            for sx, sy in ((1, 1), (1, -1), (-1, -1), (-1, 1))]


def convex_hull(points):
    pts = sorted(set(points))
    if len(pts) <= 2: return pts
    def cross(o, a, b): return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lower, upper = [], []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0: lower.pop()
        lower.append(p)
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0: upper.pop()
        upper.append(p)
    return lower[:-1] + upper[:-1]                                    # counter-clockwise


def support_margin(com_xy, feet, min_force=0.1 * BODY_WEIGHT_N):
    """Signed distance (m) from the centre-of-mass ground projection to the edge of the support polygon formed by the
    feet that carry at least `min_force` (positive = inside). feet: [(normal force N, [corner xy])]. None = no support."""
    corners = [c for force, cs in feet if force >= min_force for c in cs]
    hull = convex_hull(corners)
    if len(hull) < 3: return None
    margin = float("inf")
    for (ax, ay), (bx, by) in zip(hull, hull[1:] + hull[:1]):
        length = ((bx - ax) ** 2 + (by - ay) ** 2) ** 0.5
        margin = min(margin, ((bx - ax) * (com_xy[1] - ay) - (by - ay) * (com_xy[0] - ax)) / length)
    return margin


def catmull_rom(times, values, t):
    """C1-continuous interpolation through (times[i], values[i]); zero velocity at both ends."""
    if t <= times[0]: return values[0]
    if t >= times[-1]: return values[-1]
    i = max(k for k in range(len(times) - 1) if times[k] <= t)
    t0, t1 = times[i], times[i + 1]; h = t1 - t0; u = (t - t0) / h
    def slope(k):
        if k == 0 or k == len(times) - 1: return 0.0
        return (values[k + 1] - values[k - 1]) / (times[k + 1] - times[k - 1])
    p0, p1, m0, m1 = values[i], values[i + 1], slope(i) * h, slope(i + 1) * h
    return ((2 * u ** 3 - 3 * u ** 2 + 1) * p0 + (u ** 3 - 2 * u ** 2 + u) * m0
            + (-2 * u ** 3 + 3 * u ** 2) * p1 + (u ** 3 - u ** 2) * m1)


def min_jerk(times, values, t):
    """Minimum-jerk blend per segment: zero velocity and acceleration at every keyframe."""
    if t <= times[0]: return values[0]
    if t >= times[-1]: return values[-1]
    i = max(k for k in range(len(times) - 1) if times[k] <= t)
    u = (t - times[i]) / (times[i + 1] - times[i])
    return values[i] + (values[i + 1] - values[i]) * u * u * u * (10 + u * (-15 + 6 * u))


def read_motion_file(path):
    """Webots .motion -> (joint names, [(time_s, [angles])])."""
    with open(path) as f:
        lines = [line.strip() for line in f if line.strip()]
    names = lines[0].split(",")[2:]
    rows = []
    for line in lines[1:]:
        parts = line.split(",")
        m, s, ms = parts[0].split(":")
        rows.append((int(m) * 60 + int(s) + int(ms) / 1000.0, [float(v) for v in parts[2:]]))
    return names, rows
