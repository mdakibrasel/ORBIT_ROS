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
    yaw_deg: float                            # the robot's heading at the table: straight at its front, or turned by
                                              # the placement yaw compensation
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


def fold_yaw_deg(yaw_deg):
    """An angle folded to the box's 90-degree symmetry, in (-45, 45]."""
    d = yaw_deg % 90.0
    return d - 90.0 if d > 45.0 else d


# Placement yaw compensation (fix log #111). The box is rigid in the locked hand, so its yaw relative to the robot does
# not change between the lift and the release; a box picked up turned (or turned by closing the fingers) is put down
# turned by the same amount when the robot faces the table squarely. Live 9 December (slot_layout_20261209T021109Z) three
# placements landed within 4 mm of the slot centre but 22-41 degrees off the table axis (limit 20). Standing turned by the
# opposite amount at the destination puts the box down along the table. The heading tolerance of the settle (11 deg)
# still applies.
YAW_COMPENSATION_MIN_DEG = 5.0      # below this the square stance (validated live) is kept
TORSO_HALF_WIDTH_M = 0.10           # a turned stance brings a shoulder this far sideways times sin(offset) nearer the edge


def placement_yaw_offset(table, box_yaw_deg, robot_yaw_deg, minimum=YAW_COMPENSATION_MIN_DEG):
    """Heading offset (deg, added to the square facing yaw) at which a box held at `box_yaw_deg` while the robot faces
    `robot_yaw_deg` is released along the table's axis; 0 when the box would already land within `minimum`."""
    held = box_yaw_deg - robot_yaw_deg                      # fixed while the box is locked in the hand
    off = fold_yaw_deg(facing_yaw(table) + held - table["rot"])
    return 0.0 if abs(off) < minimum else -off


YAW_PARTIAL_STEP_DEG = 1.0


def partial_yaw_offsets(offset_deg, step=YAW_PARTIAL_STEP_DEG, minimum=YAW_COMPENSATION_MIN_DEG):
    """Smaller turns in the direction of `offset_deg`, largest first, down to `minimum`."""
    sign, size, out = math.copysign(1.0, offset_deg), abs(offset_deg) - step, []
    while size >= minimum:
        out.append(sign * size)
        size -= step
    return out


def turned_approach(approach_to, offset_deg, blocked):
    """(approach, offset used) for the largest safe turn up to `offset_deg`, or (None, 0.0) when no turn is safe.

    Near a wall or the washing machine the full compensation turn can have no safe stance while a smaller one has (fix
    log #137; live 14 Dec slot_layout4: 31 deg refused at slot 7 of table 2, placed square, released 26.4 deg off). The
    box is rigid in the hand (#111), so every degree turned is a degree less at the release. `approach_to(offset)` applies
    all stance checks; `blocked(offset)` is True when a neighbour would lie under the forearm."""
    for offset in (offset_deg, *partial_yaw_offsets(offset_deg)):
        if blocked(offset):
            continue
        approach = approach_to(offset)
        if approach is not None:
            return approach, offset
    return None, 0.0


# Pickup stance yaw (fix log #117). The fingers push the box into the parked thumb (the anvil, fix log #116); whether
# the push turns the box into the thumb or past it depends on where the finger meets it relative to its centre (Mason's
# voting theorem for quasi-static pushing, IJRR 1986; push-grasping: Dogar and Srinivasa, IROS 2010). Measured on all 22
# grasps with diagnostics before 9 Dec 08:00 (box yaw relative to the robot's measured heading, folded to the box's
# 90-degree symmetry): boxes turned -43 to -18 degrees were held 10 of 10 (a corner meets the finger first and the
# turn is always the same way); boxes square to the table (|yaw| <= 13) 7 of 12, with no trend in the heading error.
# A box is therefore picked up from a stance turned so that it stands at PICKUP_BOX_YAW_DEG to the robot.
PICKUP_BOX_YAW_DEG = -32.0          # centre of the measured 10-of-10 range
PICKUP_BOX_YAW_BAND_DEG = 10.0      # a box already within this of the target is picked up from the square stance


def pickup_yaw_offset(table, box_yaw_deg, target=PICKUP_BOX_YAW_DEG, band=PICKUP_BOX_YAW_BAND_DEG):
    """Heading offset (deg, added to the square facing yaw) from which a box at world yaw `box_yaw_deg` stands at
    `target` degrees to the robot (folded to the box's symmetry); 0 when it already stands within `band` of it."""
    rel = fold_yaw_deg(box_yaw_deg - facing_yaw(table))
    if abs(fold_yaw_deg(rel - target)) <= band:
        return 0.0
    return fold_yaw_deg(rel - target)


def find_approach(target, table, obstacles, start, joint_positions, limits, clearance, robot_z=0.306,
                  wall_clearance=0.2, furniture_clearance=0.3, yaw_offset_deg=0.0):
    """Front-facing approach to a hand target on a wall-backed table, or None when no safe reachable stance exists.

    The stance keeps the torso clear of the table edge, stays `wall_clearance` from walls and `furniture_clearance` from
    other furniture (the motion guard's limit), leaves the box within the right hand's workspace even after a full
    forward step lands short or long, and has a guarded path from `start` to the pre-position. `yaw_offset_deg` turns the
    stance from square (placement yaw compensation, at most 45 degrees); the hand target stays where it is in the robot's
    frame, and the torso keeps a larger gap to the edge because a shoulder comes nearer."""
    if len(limits) != len(ARM_JOINTS):
        raise ValueError("right-arm joint limits do not match the reach model")
    if (len(target) != 3 or len(start) != 2 or not all(math.isfinite(v) for v in (*target, *start))
            or not math.isfinite(clearance) or clearance <= 0 or not math.isfinite(robot_z)):
        raise ValueError("invalid table approach geometry")
    if joint_positions is not None and not all(name in joint_positions for name in ARM_JOINTS):
        raise ValueError("joint positions do not include the right arm")
    if not math.isfinite(yaw_offset_deg) or abs(yaw_offset_deg) > 45.0:
        raise ValueError("invalid stance yaw offset")
    yaw = facing_yaw(table) + yaw_offset_deg
    stand_gap = STAND_GAP_MIN + TORSO_HALF_WIDTH_M * math.sin(math.radians(abs(yaw_offset_deg)))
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
        if house.room_of(*base) != room or _gap(*closest, table) < stand_gap - 1e-6:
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


# Edge-to-edge gap a free slot needs to every box measured on the table: room for the fingers on either side when the
# box is placed there and later picked up again. 0.01 m (the old value) admitted a slot 5.0 cm from a box that an earlier
# failed grasp had pushed off its slot; placing there and picking up again pushed that neighbour 2 cm (live 8 Dec,
# box_routes, fix log #94). Regular slots are 0.09 m apart (gap 0.065 m), so every regular slot still passes.
SLOT_CLEARANCE_M = 0.03


# A box this close to a placement spot along the row counts as its neighbour (slots are 0.09 m apart)
NEIGHBOUR_M = 0.12


def placement_risk(spot, occupied, facing_yaw_deg):
    """(wrist_side, neighbours) for placing a box at `spot` with the right hand while facing the table at
    `facing_yaw_deg`: wrist_side is True when a box stands within NEIGHBOUR_M on the robot's RIGHT of the spot (the side
    the right wrist and forearm reach over), neighbours counts boxes within NEIGHBOUR_M. Sorting free spots by this puts
    spots with a box under the wrist last (live 8 Dec, box_routes3, fix log #97: placing orange into slot 1 of table 2
    the right wrist hit the green box in slot 2 at z 0.39 m; red in slot 0 ended on the floor during the retry)."""
    yaw = math.radians(facing_yaw_deg)
    right = (math.sin(yaw), -math.cos(yaw))
    wrist, near = False, 0
    for o in occupied:
        dx, dy = o["x"] - spot[0], o["y"] - spot[1]
        if math.hypot(dx, dy) > NEIGHBOUR_M: continue
        near += 1
        if dx * right[0] + dy * right[1] > 0.02: wrist = True
    return wrist, near


# Fixed layout: every table has one row of eight slots (house.TABLE_BOX_SLOTS, 0.09 m apart, slot 0 nearest the number
# badge); the table is 0.16 m deep, so one row is all it holds. A box whose centre is within SLOT_TOLERANCE_M of a slot
# centre stands IN that slot; a box further from every slot centre is "off slot" (for example nudged by a missed grasp).
# Placement aims at the slot centre; measured placement errors in the live runs were 0.1-7.8 mm.
SLOT_TOLERANCE_M = 0.02
# A placed box must lie along the table: its yaw relative to the table, folded to the box's 90-degree symmetry, may be at
# most this far off (the boxes are square in plan, so 0 and 90 degrees look the same).
SLOT_YAW_TOLERANCE_DEG = 20.0


def slot_centres(table):
    """World (x, y) of the table's eight slots, in slot order."""
    return [house.table_slot_xy(table, offset) for offset in house.TABLE_BOX_SLOTS]


def slot_index(table, xy, tolerance=SLOT_TOLERANCE_M):
    """Index of the slot whose centre is within `tolerance` of `xy`, or None (off slot)."""
    best = min(((k, math.dist(c, xy[:2])) for k, c in enumerate(slot_centres(table))), key=lambda kd: kd[1])
    return best[0] if best[1] <= tolerance else None


def yaw_off_table_deg(box_yaw_deg, table):
    """How far a box's yaw is from lying along the table, in degrees, folded to the box's 90-degree symmetry (0..45)."""
    d = (box_yaw_deg - table["rot"]) % 90.0
    return min(d, 90.0 - d)


def table_slots(table, occupied, box_size=house.CHOCOLATE_BOX_SIZE, clearance=SLOT_CLEARANCE_M):
    """Inventory of the table's eight slots from the boxes measured on it. `occupied`: dicts with x, y (and optional
    sx, sy, "object", "yaw_deg"). Each slot: {"slot", "xy", "state", "box"}; state is "occupied" (a box stands in it),
    "blocked" (free, but an off-slot box is too close to place there) or "free". Also returns the boxes standing off slot:
    away from every slot centre, in an already occupied slot, or turned more than SLOT_YAW_TOLERANCE_DEG from the table
    axis (the same limit a placement must meet; a turned box needs more room than its slot and is put straight again)."""
    sx, sy = house.aligned_size(*box_size, table["rot"])
    slots = [{"slot": k, "xy": [round(c[0], 4), round(c[1], 4)], "state": "free", "box": None}
             for k, c in enumerate(slot_centres(table))]
    off_slot = []
    for o in occupied:
        k = slot_index(table, (o["x"], o["y"]))
        turned = o.get("yaw_deg") is not None and yaw_off_table_deg(o["yaw_deg"], table) > SLOT_YAW_TOLERANCE_DEG
        if k is None or turned or slots[k]["state"] == "occupied":
            off_slot.append(o)
        else:
            slots[k].update(state="occupied", box=o.get("object"))
    free_xy = {tuple(p) for p in free_table_spots(table, occupied, box_size=box_size, clearance=clearance)}
    for s in slots:
        if s["state"] == "free" and not any(math.dist(p, s["xy"]) < 1e-3 for p in free_xy):
            s["state"] = "blocked"
    return slots, off_slot


# Centre distance below which a box on the robot's right of the box being picked is under the right wrist. Regular
# neighbours are 0.09 m apart and were picked past many times; a box 0.045 m away was hit every time (box_routes5b).
PICKUP_WRIST_CLEAR_M = 0.07


def pickup_wrist_neighbours(center, others, facing_yaw_deg, clear=PICKUP_WRIST_CLEAR_M):
    """Boxes in `others` (dicts with x, y, optional object) within `clear` of `center` on the robot's right side while
    facing the table at `facing_yaw_deg`, nearest first, each with distance_m."""
    yaw = math.radians(facing_yaw_deg)
    right = (math.sin(yaw), -math.cos(yaw))
    out = []
    for o in others:
        dx, dy = o["x"] - center[0], o["y"] - center[1]
        d = math.hypot(dx, dy)
        if d < clear and dx * right[0] + dy * right[1] > 0.02:
            out.append({**o, "distance_m": round(d, 4)})
    return sorted(out, key=lambda o: o["distance_m"])


PICKUP_FOREARM_REACH_M = 0.13   # box centres within this of the target, behind it on the right, lie under the forearm
PICKUP_FOREARM_BEHIND_M = 0.02  # "behind": more than this back from the target along the stance heading


def pickup_forearm_neighbours(center, others, stance_yaw_deg, reach=PICKUP_FOREARM_REACH_M, behind=PICKUP_FOREARM_BEHIND_M):
    """Boxes in `others` that a TURNED pickup stance (#117) brings under the right forearm (fix log #122). The right
    arm reaches the box from behind-right; from the square stance a slot neighbour stands level with the box (forward
    offset 0) beside the hand, which every square grasp tolerated, but turning the body by the offset moves the same
    neighbour behind the box on the right, into the forearm's path (live 9 Dec: +32 deg stance, neighbour 9 cm away
    -> 4.8 cm behind, 7.6 cm right; RWristYaw touched it and tipped it). Nearest first, with distance_m."""
    yaw = math.radians(stance_yaw_deg)
    fwd, left = (math.cos(yaw), math.sin(yaw)), (-math.sin(yaw), math.cos(yaw))
    out = []
    for o in others:
        dx, dy = o["x"] - center[0], o["y"] - center[1]
        d = math.hypot(dx, dy)
        if d < reach and dx * fwd[0] + dy * fwd[1] < -behind and dx * left[0] + dy * left[1] < -behind:
            out.append({**o, "distance_m": round(d, 4)})
    return sorted(out, key=lambda o: o["distance_m"])


def slot_choice_key(index, occupied_indices):
    """Deterministic order in which free slots are filled: first the slots WITHOUT a box in the next slot (index + 1),
    which on every table is on the robot's right, under the right wrist when placing (placement_risk, fix log #97);
    then the lowest index. Boxes therefore fill the row from the badge end without gaps, the same way every time.
    Used by the transfer tool and by the route planner, so planned and executed slots agree."""
    return (index + 1 in occupied_indices, index)


def free_table_spots(table, occupied, box_size=house.CHOCOLATE_BOX_SIZE, badge=True, clearance=SLOT_CLEARANCE_M):
    """Unoccupied centres among the table's eight box slots (world x, y), in slot order: at least `clearance` from the
    edge of every box in `occupied`."""
    spots = []
    sx, sy = house.aligned_size(*box_size, table["rot"])
    badge_x, badge_y = house.table_slot_xy(table, -house.TABLE_WIDTH / 2 + 0.055)
    for offset in house.TABLE_BOX_SLOTS:
        if abs(offset) + box_size[0] / 2 > house.TABLE_WIDTH / 2 or box_size[1] > house.TABLE_DEPTH:
            continue
        x, y = house.table_slot_xy(table, offset)
        if badge and abs(x - badge_x) < (0.085 + sx) / 2 + 0.01 and abs(y - badge_y) < (0.085 + sy) / 2 + 0.01:
            continue
        if any(abs(x - item["x"]) < (sx + item["sx"]) / 2 + clearance and
               abs(y - item["y"]) < (sy + item["sy"]) / 2 + clearance for item in occupied):
            continue
        spots.append((x, y))
    return spots


