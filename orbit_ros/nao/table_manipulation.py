"""Front-facing tabletop approach and placement geometry for Webots NAO transfers.

Every numbered table stands with its back against a wall, so the NAO always works from the table's front: it walks to a
pre-position in the open room, turns to face the table squarely, lines up with side steps, walks the last short distance
forward and reaches straight ahead with its right hand. Distances below are measured live in Webots R2025a:
one Forwards.motion cycle moves ~0.095 m, one Backwards.motion ~0.097 m, one side step ~0.065 m, and the walking torso
stands ~0.306 m above the floor.
"""
from __future__ import annotations

from dataclasses import dataclass
from functools import lru_cache
import math

from . import house
from .reach_kinematics import ARM_JOINTS, solve_pinch

# The sideways pinch aims 2.4 cm above the box centre: with the palm facing sideways the fingers stack vertically and the
# lower ones reach ~3 cm below the grasp point, so lower aims put the hand on the tabletop (measured live: contact at
# +0.8 cm, none and a firm grip at +2.4 cm, the fingers curling down around the 3 cm box).
GRASP_HEIGHT_OFFSET = 0.024
# Where the sideways pinch reaches a box on a tabletop (robot frame, metres): forward f and lateral ly (right negative).
# The reachable set is a diagonal band about 2 cm deep inside this window; the final steps are planned onto it
# (plan_settle) from the measured step lengths below.
REACH_F = (0.205, 0.255)
REACH_LY = (-0.13, -0.075)       # live: at -0.071 the hand still closed at -0.098, beside the box (table 3 end slot)
NOMINAL_F, NOMINAL_LY = 0.235, -0.10
# The torso's front is ~0.06 m ahead of the robot origin: keep the origin at least this far from the table's front edge.
STAND_GAP_MIN = 0.055
PREPOSITION_BACK = 0.45            # pre-position: this far behind the manipulation base, in the open room
PREPOSITION_BACKS = (PREPOSITION_BACK, 0.35, 0.30)
FORWARD_STEP, SIDE_STEP = 0.095, 0.065
# Measured live in Webots R2027a with the arm held forward (robot frame: forward, left), metres per motion.
SETTLE_STEPS = {"forward": (0.097, 0.0), "backward": (-0.097, 0.0), "forward_short": (0.042, 0.0),
                "backward_short": (-0.043, 0.0), "side_left": (0.0, 0.065), "side_right": (0.0, -0.065),
                "side_left_short": (0.0, 0.038), "side_right_short": (0.0, -0.042)}
SETTLE_MARGIN = 0.004              # a planned landing must stay reachable this far off in every direction (step noise)


@dataclass(frozen=True)
class TableApproach:
    target: tuple[float, float, float]        # world grasp / placement point for the hand
    base: tuple[float, float]                 # nominal manipulation stance (robot origin)
    preposition: tuple[float, float]          # where the guarded walk ends, facing the table
    yaw_deg: int                              # the robot's heading at the table: straight at its front
    arm_solution: tuple[float, ...]
    path: tuple[tuple[float, float], ...]
    final_motion: str


def _gap(x: float, y: float, box: dict) -> float:
    return max(abs(x - box["x"]) - box["sx"] / 2, abs(y - box["y"]) - box["sy"] / 2)


def _path_length(path) -> float:
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(path, path[1:]))


def facing_yaw(table) -> int:
    """Heading of a robot that faces the table's front squarely (degrees)."""
    _, (fx, fy) = house.table_axes(table)
    return int(round(math.degrees(math.atan2(-fy, -fx))))


def robot_frame(target_xy, pose_xy, yaw_deg):
    """(forward, left) of a world point seen from a robot pose."""
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    dx, dy = target_xy[0] - pose_xy[0], target_xy[1] - pose_xy[1]
    return dx * c + dy * s, -dx * s + dy * c


@lru_cache(maxsize=8192)
def _solve_cached(target, limits):
    try:
        solution = solve_pinch(target, limits)
    except ValueError:
        return None
    return tuple(solution) if solution is not None else None


def reachable(forward, left, z, limits):
    """Sideways-pinch arm solution for a box centre in the robot frame, or None."""
    return _solve_cached((round(forward, 3), round(left, 3), round(z, 3)), tuple(tuple(map(float, l)) for l in limits))


def _robust(forward, left, z, limits, margin=SETTLE_MARGIN):
    """Reachable with margin AND inside the band where the pinch was validated live (REACH_F x REACH_LY). The arm model
    also solves boxes outside that band (e.g. 0.187 m ahead) but is ~3 cm off there, so the fingers closed beside the box."""
    if not (REACH_F[0] + margin <= forward <= REACH_F[1] - margin and REACH_LY[0] + margin <= left <= REACH_LY[1] - margin):
        return False
    return all(reachable(forward + df, left + dl, z, limits) is not None
               for df, dl in ((0, 0), (margin, 0), (-margin, 0), (0, margin), (0, -margin)))


def plan_settle(forward, left, z, limits, depth=4):
    """Shortest list of settle motions (at most `depth`) after which the box at (forward, left) is robustly inside the
    pinch reach; [] when it already is, None when no such sequence exists. A motion (df, dl) moves the robot, so the box
    is then at (forward - df, left - dl)."""
    if _robust(forward, left, z, limits):
        return []
    frontier = [((), forward, left)]
    for _ in range(depth):
        found, nxt = [], []
        for seq, f, l in frontier:
            for motion, (df, dl) in SETTLE_STEPS.items():
                nf, nl = f - df, l - dl
                if not (REACH_F[0] - 0.25 <= nf <= REACH_F[1] + 0.25 and REACH_LY[0] - 0.2 <= nl <= REACH_LY[1] + 0.2):
                    continue
                if _robust(nf, nl, z, limits):
                    found.append((math.hypot(nf - NOMINAL_F, nl - NOMINAL_LY), seq + (motion,)))
                nxt.append((seq + (motion,), nf, nl))
        if found:
            return list(min(found)[1])
        frontier = nxt
    return None


def find_approach(target, table, obstacles, start, joint_positions, limits, clearance, robot_z=0.306,
                  wall_clearance=0.2, furniture_clearance=0.3):
    """Front-facing approach to a hand target on a wall-backed table, or None when no safe reachable stance exists.

    The stance keeps the torso clear of the table edge, stays `wall_clearance` from walls and `furniture_clearance` from
    other furniture (the motion guard's limit), leaves the box within the right hand's workspace even after a full
    forward step lands short or long, and has a guarded path from `start` to the pre-position."""
    if len(limits) != len(ARM_JOINTS):
        raise ValueError("right-arm joint limits do not match the reach model")
    if (len(target) != 3 or len(start) != 2 or not all(math.isfinite(v) for v in (*target, *start))
            or not math.isfinite(clearance) or clearance <= 0 or not math.isfinite(robot_z)):
        raise ValueError("invalid table approach geometry")
    if joint_positions is not None and not all(name in joint_positions for name in ARM_JOINTS):
        raise ValueError("joint positions do not include the right arm")
    yaw = facing_yaw(table)
    c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    grasp = (float(target[0]), float(target[1]), float(target[2]) + GRASP_HEIGHT_OFFSET)
    z = grasp[2] - robot_z
    room = house.room_of(table["x"], table["y"])
    candidates = []
    for ly in (NOMINAL_LY, -0.09, -0.11, -0.08, -0.12):
        f = next((f for f in (NOMINAL_F, 0.24, 0.23, 0.245, 0.225) if _robust(f, ly, z, limits)), None)
        if f is None:
            continue
        solution = reachable(f, ly, z, limits)
        base = (grasp[0] - f * c + ly * s, grasp[1] - f * s - ly * c)
        closest = (grasp[0] - REACH_F[0] * c + ly * s, grasp[1] - REACH_F[0] * s - ly * c)
        if house.room_of(*base) != room or _gap(*closest, table) < STAND_GAP_MIN - 1e-6:
            continue
        # the stance and the closest stance the final steps may reach must be clear
        if any(any(_gap(px, py, box) < (wall_clearance if box.get("wall") else furniture_clearance)
                   for px, py in (base, closest))
               for box in obstacles if box.get("label") != table["label"]):
            continue
        # pre-position in the open room, as far back as the furniture allows (dining chairs crowd some tables)
        for back in PREPOSITION_BACKS:
            preposition = (base[0] - back * c, base[1] - back * s)
            if house.room_of(*preposition) != room or any(
                    _gap(*preposition, box) < clearance for box in obstacles if box.get("label") != table["label"]):
                continue
            path = house.plan_path(start, preposition, obstacles, clearance)
            if path is None:
                continue
            candidates.append(((_path_length(path), abs(ly - NOMINAL_LY), -back), TableApproach(
                grasp, base, preposition, yaw, solution, tuple(path), "forward")))
            break
    return min(candidates, key=lambda item: item[0])[1] if candidates else None


def front_stand(table, distance=0.55):
    """A point in front of the table centre and the heading that faces it (for go_to_table)."""
    _, (fx, fy) = house.table_axes(table)
    reach = house.TABLE_DEPTH / 2 + distance
    return (table["x"] + fx * reach, table["y"] + fy * reach), facing_yaw(table)


def free_table_spots(table, occupied, box_size=house.CHOCOLATE_BOX_SIZE, badge=True):
    """Unoccupied centres among the table's eight box slots (world x, y), in slot order."""
    spots = []
    sx, sy = house.aligned_size(*box_size, table["rot"])
    badge_x, badge_y = house.table_slot_xy(table, -house.TABLE_WIDTH / 2 + 0.055)
    for offset in house.TABLE_BOX_SLOTS:
        if abs(offset) + box_size[0] / 2 > house.TABLE_WIDTH / 2 or box_size[1] > house.TABLE_DEPTH:
            continue
        x, y = house.table_slot_xy(table, offset)
        if badge and abs(x - badge_x) < (0.085 + sx) / 2 + 0.01 and abs(y - badge_y) < (0.085 + sy) / 2 + 0.01:
            continue
        if any(abs(x - item["x"]) < (sx + item["sx"]) / 2 + 0.01 and
               abs(y - item["y"]) < (sy + item["sy"]) / 2 + 0.01 for item in occupied):
            continue
        spots.append((x, y))
    return spots
