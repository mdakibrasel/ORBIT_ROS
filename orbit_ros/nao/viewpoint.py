"""Adaptive Webots R2027a viewpoint for the ORBIT NAO house (Phase 12, extended Phase 16). Display only.

A viewpoint change NEVER calls the LLM, moves the robot, resets physics or changes the robot pose. It only writes the Viewpoint node's
fields through the EXISTING Supervisor (WebotsNao.sup) — no second Supervisor, no competing controller loop. Camera following uses
Webots' built-in Viewpoint `follow`/`followType`/`followSmoothness`; target framing uses a self-contained look-at rotation.

Modes: overview | follow | closeup | target | human | demo | reset, plus zoom (in | out | numeric factor). The module is standard-library
only and degrades gracefully: if the installed Webots build lacks a field it falls back to setting position/orientation directly, and
records what it used.

Design notes (Phase 16):
  * overview is an angled bird's-eye (not straight-down) so the ~0.57 m NAO is recognisable against the ~10x8 m house (walls ~2.4 m).
  * closeup frames the NAO tightly from a readable three-quarter angle.
  * human frames the animated actor (DEF ORBIT_HUMAN) the same way, if that node exists in the loaded world.
  * zoom DOLLIES the camera along its view axis (moves closer/further) rather than changing FOV, so geometry/perspective stay honest;
    the camera is clamped to a minimum height and a sane distance range so a zoom can never bury the camera in the floor.
"""
from __future__ import annotations
import math, os, time
from . import house

HOUSE_W, HOUSE_H = 10.0, 8.0
HOUSE_CENTER = (HOUSE_W / 2.0, HOUSE_H / 2.0)       # (5, 4)
WALL_H = 2.4
HUMAN_DEF = "ORBIT_HUMAN"

# The saved overview kept for reset()/restore compatibility (matches DEF ORBIT_VIEW in orbit_house.wbt): straight down over the
# centre with north (+y) up the screen, so the 10 m side runs across the wide viewport; 24 m is the closest height that keeps
# the 8 m side (and the wall tops) inside the measured 1314x627 view. (It used to be 30 m with +x up: 35% of the width used.)
OVERVIEW_SAVED = {"position": [5.0, 4.0, 24.0], "orientation": [-0.57735, 0.57735, 0.57735, 2.094395]}
OVERVIEW = OVERVIEW_SAVED               # backward-compatible alias: the saved, restorable top-down view (reset() restores it)
FOLLOW_TYPES = ("None", "Tracking Shot", "Mounted Shot", "Pan and Tilt Shot")

# Phase-16 framing constants (metres). Camera is never placed below MIN_CAM_H.
MIN_CAM_H = 2.8
ZOOM_DIST_MIN, ZOOM_DIST_MAX = 1.5, 40.0            # how close / far a dolly may bring the camera to its look-at point
ZOOM_FRAMES = 6                                     # rendered frames one zoom step glides over
ZOOM_STEP = 1.35                                    # multiplicative factor for a single zoom in/out
ANCHOR_MIN_DIST = 0.6                               # an anchored zoom stops this far from its anchor point
CAM_FLOOR_Z = 0.4                                   # and never takes the camera below this height
USER_EPS_M, USER_EPS_DIR = 1e-3, 1e-3               # a viewpoint change larger than this was made in the Webots window
try: USER_HOLD_S = float(os.environ.get("ORBIT_VIEW_USER_HOLD_S", "6"))
except ValueError: USER_HOLD_S = 6.0                # tracking waits this long after the last mouse move before taking over


def view_forward(rot):
    """Unit view direction (local +x) of a Webots Viewpoint axis-angle rotation."""
    x, y, z, a = rot
    n = math.sqrt(x * x + y * y + z * z) or 1.0
    x, y, z = x / n, y / n, z / n
    c, s, t = math.cos(a), math.sin(a), 1 - math.cos(a)
    return [t * x * x + c, t * x * y + s * z, t * x * z - s * y]


def anchored_dolly(pos, anchor, factor, d_min=ANCHOR_MIN_DIST, d_max=ZOOM_DIST_MAX, floor_z=CAM_FLOOR_Z):
    """Move the camera along the line from the anchor through the camera, scaling its distance by `factor`.

    The orientation is not changed, so the anchor stays at the same place in the image (cursor-centred zoom). The new
    distance is limited to [d_min, d_max] and the camera is kept above floor_z, all by stopping on the same line."""
    v = [pos[i] - anchor[i] for i in range(3)]
    d = math.sqrt(sum(c * c for c in v))
    if d < 1e-9: return list(pos), d, d
    u = [c / d for c in v]
    nd = min(max(d, d_max), max(min(d, d_min), d * factor))
    if u[2] < -1e-9 and nd > d:                               # camera below the anchor: zooming out must not go under the floor
        nd = max(d, min(nd, (anchor[2] - floor_z) / -u[2]))
    return [anchor[i] + u[i] * nd for i in range(3)], d, nd


def look_at_rotation(pos, target):
    """Viewpoint axis-angle that looks from pos at target. Webots viewpoints look along local +x, +z up; R = Rz(yaw)*Ry(pitch),
    pitch>0 tilts down. Copied (pure math, no deps) from the display-only helper so the NAO runtime stays free of legacy code."""
    dx, dy, dz = (target[i] - pos[i] for i in range(3))
    yaw, pitch = math.atan2(dy, dx), math.atan2(-dz, math.hypot(dx, dy))
    cy, sy, cp, sp = math.cos(yaw), math.sin(yaw), math.cos(pitch), math.sin(pitch)
    R = [[cy * cp, -sy, cy * sp], [sy * cp, cy, sy * sp], [-sp, 0.0, cp]]
    ang = math.acos(max(-1.0, min(1.0, (R[0][0] + R[1][1] + R[2][2] - 1) / 2)))
    if ang < 1e-9: return [0.0, 0.0, 1.0, 0.0]
    if abs(ang - math.pi) < 1e-6:
        ax = [math.sqrt(max(0.0, (R[i][i] + 1) / 2)) for i in range(3)]
        if ax[0] > 1e-6: ax[1], ax[2] = math.copysign(ax[1], R[0][1]), math.copysign(ax[2], R[0][2])
        elif ax[1] > 1e-6: ax[2] = math.copysign(ax[2], R[1][2])
        return [*ax, ang]
    k = 2 * math.sin(ang)
    return [(R[2][1] - R[1][2]) / k, (R[0][2] - R[2][0]) / k, (R[1][0] - R[0][1]) / k, ang]


def _framing_pose(look_xy, look_z, dist, height, bearing_deg):
    """A three-quarter camera that looks at (look_xy, look_z) from `dist` away on compass `bearing_deg`, at `height` (clamped)."""
    b = math.radians(bearing_deg)
    height = max(MIN_CAM_H if height >= MIN_CAM_H else height, height)   # keep callers' intent but never below MIN later
    pos = [look_xy[0] + dist * math.cos(b), look_xy[1] + dist * math.sin(b), max(MIN_CAM_H, height)]
    return pos, look_at_rotation(pos, [look_xy[0], look_xy[1], look_z])


def follow_pose(robot_xy, bearing_deg=215.0, dist=3.2, height=2.3):
    """A three-quarter chase position behind/above the robot, looking at it. Used for target/manual framing; built-in `follow`
    handles ordinary following. bearing is the camera's compass offset so the robot is seen from a readable angle."""
    b = math.radians(bearing_deg)
    pos = [robot_xy[0] + dist * math.cos(b), robot_xy[1] + dist * math.sin(b), max(MIN_CAM_H, height)]
    return pos, look_at_rotation(pos, [robot_xy[0], robot_xy[1], 0.35])


# Task-aware tracking (December 2026). The camera follows what the NAO is doing: behind and above it looking along its heading
# while it walks, or from behind-and-beside it framing the hand, the box and the table while it works at a table. It stays inside
# the robot's room with a clear line of sight, its tilt is limited (never a straight-down floor view), and it moves smoothly.
TRACK_EVERY_STEPS = 4                               # update every 4 simulation steps (~64 ms at the house's 16 ms step)
TRACK_DIST = {"walk": 2.0, "work": 1.5, "clean": 1.9}     # metres from the look-at point (times zoom_scale)
TRACK_HEIGHT = {"walk": 1.25, "work": 1.35, "clean": 1.25}
TRACK_FOV = 1.0                                     # rad, while tracking (Webots default 0.785): more workspace in view
DEFAULT_FOV = 0.785398                              # restored for the overview framings, which were measured with it
BRUSH_AHEAD = 0.32                                  # CleaningBrush plate centre ahead of the robot (humanoid.py)
TRACK_DIST_MIN, TRACK_DIST_MAX = 1.1, 4.0
ZOOM_SCALE_MIN, ZOOM_SCALE_MAX = 0.6, 1.8
PITCH_MIN_DEG, PITCH_MAX_DEG = 12.0, 40.0           # how far the tracking camera may look down (never a floor-only view)
FOCUS_MAX_SPAN = 3.0                                # a work focus further than this from the robot is ignored (walking view)
TAU_POS, TAU_LOOK, TAU_YAW = 0.6, 0.35, 0.8         # smoothing time constants (s)
MAX_CAM_SPEED = 1.6                                 # m/s: the camera never jumps within a room
YAW_DEADBAND_DEG = 6.0                              # gait sway below this does not swing the camera
GLIDE_MIN_DIST = 0.85                               # m: a glide never brings the camera closer to the robot than this
CUT_DISTANCE = 2.5                                  # a desired move longer than this (or a room change) is a cut, not a glide
STATIC_PITCH_MAX_DEG = 65.0                         # static framings and dollies: never steeper than this
VIEW_ASPECT = 627 / 1314                            # height / width of the measured Webots 3D view (fieldOfView is horizontal)
ROBOT_SPAN_Z = (0.0, 0.6)                           # feet and head height of the NAO: both must stay in the frame
FIT_MARGIN_DEG = 2.5                                # keep the robot this far inside the frame edges
# The Webots device overlays (NAO cameras, TV and station screens) cover the right of the 3D view: in the measured 1314 px view
# they start at x = 1120. The tracker centres the robot in the part left of them (the share of the half-width left free on
# the right, -1..1 image coordinates).
try: VIEW_FREE_RIGHT = float(os.environ.get("ORBIT_VIEW_FREE_RIGHT", str(2 * 1120 / 1314 - 1)))
except ValueError: VIEW_FREE_RIGHT = 2 * 1120 / 1314 - 1
FIT_FOV_MAX = 1.6                                   # rad: widest field of view the frame fit may use (wall-clamped camera)


def _wrap_deg(a):
    return (a + 180.0) % 360.0 - 180.0


def _limit_pitch(pos, look, room_ceiling=None):
    """Keep the downward tilt within [PITCH_MIN_DEG, PITCH_MAX_DEG] by adjusting the height (the room limits the reach)."""
    reach = math.hypot(pos[0] - look[0], pos[1] - look[1])
    lo = look[2] + reach * math.tan(math.radians(PITCH_MIN_DEG))
    hi = look[2] + reach * math.tan(math.radians(PITCH_MAX_DEG))
    z = min(max(pos[2], lo), hi)
    if room_ceiling is not None:
        z = min(z, room_ceiling)
    return [pos[0], pos[1], max(0.6, z)]


def task_framing(robot_xy, yaw_deg, focus_xy=None, bounds=(0.0, 0.0, HOUSE_W, HOUSE_H), zoom_scale=1.0, margin=0.3,
                 cleaning=False):
    """Desired tracking camera (position, look-at point, kind) for the robot at robot_xy heading yaw_deg.

    clean: while the brush is down, look between the robot and the brush plate so both stay in view;
    walk: look 0.4 m ahead of the robot, camera behind it (then +-30, +-60 degrees around) so the robot and the floor it is
          about to cross are both in view.
    work: look at the midpoint of the robot and the focus (box / table spot), camera behind-and-beside the robot (+-55 deg off
          straight behind, then the sides), so the hand, the object and the table front are seen together.
    A candidate is used only inside `bounds` (the robot's room) and with no wall between it and both the robot and the look-at
    point (house.blocks_view). If none fits, the camera rises above the walls behind the robot (the old safe view)."""
    rx, ry = robot_xy
    a = math.radians(yaw_deg)
    work = focus_xy is not None and math.hypot(focus_xy[0] - rx, focus_xy[1] - ry) <= FOCUS_MAX_SPAN
    if work:
        look = [(rx + focus_xy[0]) / 2, (ry + focus_xy[1]) / 2, 0.45]
        span = math.hypot(focus_xy[0] - rx, focus_xy[1] - ry)
        dist, height, kind = TRACK_DIST["work"] + 0.5 * span, TRACK_HEIGHT["work"], "work"
        offsets = (180 - 55, 180 + 55, 90, -90, 180)
    elif cleaning:
        ahead = BRUSH_AHEAD * 0.75
        look = [rx + ahead * math.cos(a), ry + ahead * math.sin(a), 0.08]
        dist, height, kind = TRACK_DIST["clean"], TRACK_HEIGHT["clean"], "clean"
        offsets = (180 - 25, 180 + 25, 180, 180 - 55, 180 + 55)     # a little to the side: the brush is not hidden by the legs
    else:
        look = [rx + 0.4 * math.cos(a), ry + 0.4 * math.sin(a), 0.2]   # robot (feet..head) and the floor ahead both in view
        dist, height, kind = TRACK_DIST["walk"], TRACK_HEIGHT["walk"], "walk"
        offsets = (180, 180 - 30, 180 + 30, 180 - 60, 180 + 60)
    dist = min(TRACK_DIST_MAX, max(TRACK_DIST_MIN, dist * zoom_scale))
    x0, y0, x1, y1 = bounds
    best = None
    for off in offsets:
        b = a + math.radians(off)
        px = min(x1 - margin, max(x0 + margin, look[0] + dist * math.cos(b)))
        py = min(y1 - margin, max(y0 + margin, look[1] + dist * math.sin(b)))
        reach = math.hypot(px - look[0], py - look[1])
        # also far enough from the ROBOT: just inside a doorway the "behind" spot is clamped to the room edge, on top of the
        # robot, while still 0.75 m from the look-at point ahead (live 2026-12-05: camera 0.33 m from the robot for 1.1 s)
        if (reach < 0.75 or math.hypot(px - rx, py - ry) < GLIDE_MIN_DIST
                or house.blocks_view(px, py, rx, ry) or house.blocks_view(px, py, look[0], look[1])):
            continue
        if best is None or reach > best[1] + 0.3:
            best = ([px, py, height], reach, off)
        if reach >= 0.8 * dist:
            best = ([px, py, height], reach, off); break
    if best is None:
        b = a + math.pi
        back = (MIN_CAM_H - look[2]) / math.tan(math.radians(PITCH_MAX_DEG))     # far enough back to keep the tilt limit
        pos = [min(HOUSE_W - margin, max(margin, look[0] + back * math.cos(b))),
               min(HOUSE_H - margin, max(margin, look[1] + back * math.sin(b))), MIN_CAM_H]
        return pos, look, kind + "_above_walls"
    return _limit_pitch(best[0], look, room_ceiling=WALL_H - 0.15), look, kind


def overview_pose():
    """Angled bird's-eye of the whole house from the south-west, high enough to see all four rooms but tilted so furniture and the
    NAO read as 3-D objects (not a flat floor-plan). Framed for the 10x8 m house and the tested Webots viewport."""
    cx, cy = HOUSE_CENTER
    pos = [-1.68, -14.36, 16.99]          # 25.5 m from the centre, 40 deg down: the closest framing that keeps every corner in view
    return pos, look_at_rotation(pos, [cx, cy, 0.6])


def _static_pitch_limit(pos, look, direction_xy):
    """Static framings sit above the walls (MIN_CAM_H). Closing in at that height used to slide the camera over the subject
    until it looked straight down at the floor (the old clamp asked for sqrt(1.5^2 - 2.5^2) -> 0 m of horizontal distance).
    The camera now keeps at least the horizontal distance that holds the tilt at STATIC_PITCH_MAX_DEG, on its own side."""
    need = (pos[2] - look[2]) / math.tan(math.radians(STATIC_PITCH_MAX_DEG))
    flat = math.hypot(pos[0] - look[0], pos[1] - look[1])
    if flat >= need:
        return pos
    dx, dy = (pos[0] - look[0], pos[1] - look[1]) if flat > 1e-6 else direction_xy
    n = math.hypot(dx, dy) or 1.0
    return [look[0] + dx / n * need, look[1] + dy / n * need, pos[2]]


def fit_robot(pos, look, robot_xy, fov=None, aspect=VIEW_ASPECT, margin_deg=FIT_MARGIN_DEG, fov_max=FIT_FOV_MAX,
              free_right=None):
    """Keep the robot (feet and head) inside the frame. -> (look, fov).

    task_framing places the camera inside the robot's room; beside a wall it is clamped to ~1 m from the robot, and aimed at
    the floor 0.4 m ahead the feet fell below the frame (live 2026-12-05: robot in view 86.5 % of a walk to the kitchen,
    pitch up to 58 deg). Here the view axis is turned the least amount that brings both feet and head inside the frame
    (margin_deg from every edge); only when the robot is taller than the frame at that distance is the field of view
    widened (up to fov_max). The camera position is never changed, so smoothing and room bounds are unaffected.
    Horizontally the robot is centred in the visible part of the view (left of the device overlays, `free_right`); before
    2026-12-06 the view turned only as far as the full frame needed, which left the robot at the edge, under the overlays."""
    free_right = VIEW_FREE_RIGHT if free_right is None else max(-0.5, min(1.0, free_right))
    fov = TRACK_FOV if fov is None else fov
    dx, dy, dz = look[0] - pos[0], look[1] - pos[1], look[2] - pos[2]
    dist = math.sqrt(dx * dx + dy * dy + dz * dz) or 1.0
    yaw, pitch = math.degrees(math.atan2(dy, dx)), math.degrees(math.atan2(-dz, math.hypot(dx, dy)))   # pitch > 0: down
    pts = []
    for z in ROBOT_SPAN_Z:
        vx, vy, vz = robot_xy[0] - pos[0], robot_xy[1] - pos[1], z - pos[2]
        pts.append((_wrap_deg(math.degrees(math.atan2(vy, vx)) - yaw), math.degrees(math.atan2(-vz, math.hypot(vx, vy)))))
    az = [p[0] for p in pts]; el = [p[1] for p in pts]

    def halves(f):
        return math.degrees(f / 2), math.degrees(math.atan(math.tan(f / 2) * aspect))
    h_half, v_half = halves(fov)
    need_v = (max(el) - min(el)) / 2 + margin_deg
    if need_v > v_half:                                   # taller than the frame: widen just enough
        fov = min(fov_max, 2 * math.atan(math.tan(math.radians(need_v)) / aspect))
        h_half, v_half = halves(fov)
    lo, hi = max(el) - (v_half - margin_deg), min(el) + (v_half - margin_deg)
    new_pitch = (max(el) + min(el)) / 2 if lo > hi else min(max(pitch, lo), hi)
    # horizontally: the robot's centre at the middle of the free part, image x = (free_right - 1) / 2 (-1 left .. 1 right edge),
    # solved on the real projection at the new pitch (a few fixed-point steps; image x is not linear in the world azimuth)
    t_half = math.tan(math.radians(h_half)); goal = math.atan((free_right - 1.0) / 2 * t_half)
    p_r = math.radians(new_pitch); shift = 0.0
    for _ in range(6):
        y_r = math.radians(yaw + shift)
        f = (math.cos(p_r) * math.cos(y_r), math.cos(p_r) * math.sin(y_r), -math.sin(p_r)); rgt = (math.sin(y_r), -math.cos(y_r), 0.0)
        xs = []
        for z in ROBOT_SPAN_Z:
            v = (robot_xy[0] - pos[0], robot_xy[1] - pos[1], z - pos[2])
            depth = sum(v[i] * f[i] for i in range(3))
            if depth <= 1e-6: break
            xs.append(sum(v[i] * rgt[i] for i in range(3)) / depth)
        if len(xs) < len(ROBOT_SPAN_Z): break
        err = math.atan((max(xs) + min(xs)) / 2) - goal          # > 0: robot right of the goal -> turn right (yaw down)
        shift -= math.degrees(err)
        if abs(err) < 1e-5: break
    if abs(new_pitch - pitch) < 1e-6 and abs(shift) < 1e-6:
        return list(look), fov
    y, p = math.radians(yaw + shift), math.radians(new_pitch)
    return [pos[0] + dist * math.cos(p) * math.cos(y), pos[1] + dist * math.cos(p) * math.sin(y), pos[2] - dist * math.sin(p)], fov


def smoothing_alpha(dt, tau):
    """First-order smoothing coefficient alpha = 1 - exp(-dt/tau) for an exponential approach (used when a smoothed glide is wanted)."""
    if tau <= 0: return 1.0
    return 1.0 - math.exp(-max(0.0, dt) / tau)


class Viewpoint:
    """Wraps the live Viewpoint node from an already-connected WebotsNao (reuses its Supervisor; creates nothing)."""
    def __init__(self, nao):
        self.nao = nao
        self.sup = getattr(nao, "sup", None)
        self.mode = "overview"
        self.last = {}
        self._look = None          # last look-at point (x,y,z); zoom dollies toward THIS, not always the robot
        self._vp = None
        self.tracking = False      # task-aware tracking (track_start); driven by the backend's per-step hook
        self.focus_fn = None       # () -> (x, y) of the current work focus, or None while walking
        self.zoom_scale = 1.0
        self._trk = None           # smoothed state: {"pos", "look", "yaw", "room"}
        self._held = False
        self._written = None       # {"pos", "fwd"}: the last viewpoint ORBIT itself set
        self._user_t = None        # monotonic time of the last viewpoint change made by the user in the Webots window
        self.user_moves = 0
        self.free_mode = False     # camera mode 'free' (set by the session): ORBIT does not move the view on its own
        self._free_view = False    # the user placed the view (or an anchored zoom did): centre zooms move along the line of sight
        self.track_log = []        # recent tracking decisions (kind, cut) for tests and diagnostics
        if self.sup is not None:
            self._vp = self.sup.getFromDef("ORBIT_VIEW") or (self.sup.getFromDef and self.sup.getSelf and None)
            if self._vp is None:
                # fall back to the world's Viewpoint via the standard getter if DEF lookup failed
                try: self._vp = self.sup.getViewpoint()      # not in all builds; guarded
                except Exception: self._vp = None

    def available(self):
        return self._vp is not None

    def _set_vec(self, field, vec):
        f = self._vp.getField(field)
        if f is not None:
            f.setSFVec3f([float(v) for v in vec])
            if field == "position": self._remember(pos=[float(v) for v in vec])
            return True
        return False

    def _set_rot(self, field, rot):
        f = self._vp.getField(field)
        if f is not None:
            f.setSFRotation([float(v) for v in rot])
            if field == "orientation":
                self._remember(fwd=view_forward(rot)); self._free_view = False     # ORBIT framed the view again
            return True
        return False

    def _get_rot(self, field="orientation"):
        f = self._vp.getField(field) if self._vp is not None else None
        try: return list(f.getSFRotation()) if f is not None else None
        except Exception: return None

    def _remember(self, pos=None, fwd=None):
        w = dict(self._written or {})
        if pos is not None: w["pos"] = pos
        if fwd is not None: w["fwd"] = fwd
        self._written = w

    def _current_pose(self):
        pos, rot = self._get_vec("position"), self._get_rot()
        return pos, (view_forward(rot) if rot else None)

    def user_moved(self):
        """True when the viewpoint differs from the last one ORBIT set: the user zoomed, panned or turned it in Webots."""
        if not self.available() or not self._written: return False
        pos, fwd = self._current_pose()
        w = self._written
        if pos is not None and w.get("pos") is not None and math.dist(pos, w["pos"]) > USER_EPS_M: return True
        if fwd is not None and w.get("fwd") is not None and math.dist(fwd, w["fwd"]) > USER_EPS_DIR: return True
        return False

    def _adopt_user_view(self):
        """Take the user's viewpoint as ORBIT's own, so it is neither overwritten nor reported again."""
        pos, fwd = self._current_pose()
        self._written = {"pos": pos, "fwd": fwd}
        self.user_moves += 1; self._free_view = True
        return pos, fwd

    def _view_center(self, pos, fwd, fallback_dist=None):
        """The point at the centre of the current image: where the view axis meets the floor-level work plane (z=0.3)."""
        if fwd is not None and fwd[2] < -0.05:
            t = (0.3 - pos[2]) / fwd[2]
            t = min(ZOOM_DIST_MAX, max(ZOOM_DIST_MIN, t))
        else:
            t = fallback_dist or 5.0
        f = fwd or [1.0, 0.0, 0.0]
        return [pos[i] + f[i] * t for i in range(3)]

    def _get_vec(self, field):
        f = self._vp.getField(field)
        if f is not None:
            try: return list(f.getSFVec3f())
            except Exception: return None
        return None

    def _set_follow(self, name, ftype="Tracking Shot", smoothness=0.4):
        """Use the built-in Viewpoint following if the fields exist. Returns the fields actually set."""
        used = {}
        f = self._vp.getField("follow")
        if f is not None:
            try: f.setSFString(name); used["follow"] = name
            except Exception: pass
        ft = self._vp.getField("followType")
        if ft is not None:
            try: ft.setSFString(ftype); used["followType"] = ftype
            except Exception: pass
        fs = self._vp.getField("followSmoothness")
        if fs is not None:
            try: fs.setSFFloat(float(smoothness)); used["followSmoothness"] = smoothness
            except Exception: pass
        return used

    def _set_fov(self, fov):
        f = self._vp.getField("fieldOfView") if self._vp is not None else None
        if f is not None:
            try: f.setSFFloat(float(fov))
            except Exception: pass

    def _clear_follow(self):
        f = self._vp.getField("follow")
        if f is not None:
            try: f.setSFString("")
            except Exception: pass

    def _aim(self, pos, look):
        """Set the camera position + a look-at orientation AND remember the look-at point so a subsequent zoom dollies toward it."""
        self._set_vec("position", pos)
        self._set_rot("orientation", look_at_rotation(pos, look))
        self._look = [float(look[0]), float(look[1]), float(look[2])]

    # ---- task-aware tracking ----
    def track_start(self, focus_fn=None):
        """Follow what the robot is doing (see task_framing). The backend calls track_update every TRACK_EVERY_STEPS steps."""
        if not self.available(): return self._record("track", ok=False, reason="no viewpoint node")
        self._clear_follow()
        self.focus_fn, self.tracking, self._trk, self._held = focus_fn, True, None, False
        self._set_fov(TRACK_FOV); self._fov = TRACK_FOV
        hook_owner = self.nao
        if hasattr(hook_owner, "view_hook"):
            hook_owner.view_hook = self.track_update
        self.track_update(cut=True)
        return self._record("track", ok=True, zoom_scale=self.zoom_scale)

    def track_stop(self):
        if self.tracking: self._set_fov(DEFAULT_FOV)
        self.tracking = False
        if getattr(self.nao, "view_hook", None) == self.track_update:
            self.nao.view_hook = None

    def hold(self):
        """Pause tracking (an experiment screenshot is placing the camera)."""
        self._held = True

    def release(self):
        """Resume tracking after a hold with a cut to the current framing (no glide from the screenshot position)."""
        self._held = False
        if self.tracking: self._trk = None

    def _robot_state(self):
        try:
            p, R = self.nao.node.getPosition(), self.nao.node.getOrientation()
        except Exception:
            return None
        upright = R[8] >= 0.5                         # torso up-axis: lying or fallen when below 0.5
        return (p[0], p[1]), math.degrees(math.atan2(R[3], R[0])), upright

    def track_update(self, cut=False):
        if not self.tracking or self._held or not self.available(): return None
        now = time.monotonic()
        if self.user_moved():                       # zoom/pan/orbit in the Webots window: the user has the camera
            if self._user_t is None:
                self.track_log.append({"kind": "user", "cut": False, "room": None}); del self.track_log[:-50]
            self._adopt_user_view(); self._user_t = now
            return {"kind": "user", "held": True, "cut": False}
        if self._user_t is not None:
            if now - self._user_t < USER_HOLD_S:
                return {"kind": "user", "held": True, "cut": False}
            return_from_user = True                 # idle long enough: glide back, keeping the user's zoom
        else:
            return_from_user = False
        state = self._robot_state()
        if state is None: return None
        xy, yaw, upright = state
        if return_from_user:
            self._user_t = None
            upos, ufwd = self._current_pose()
            if upos is not None:
                ref, _, _ = task_framing(xy, yaw, None, (0.0, 0.0, HOUSE_W, HOUSE_H), self.zoom_scale)
                d_user, d_ref = math.dist(upos, [xy[0], xy[1], 0.3]), math.dist(ref, [xy[0], xy[1], 0.3])
                if d_ref > 1e-6:
                    self.zoom_scale = max(ZOOM_SCALE_MIN, min(ZOOM_SCALE_MAX, self.zoom_scale * d_user / d_ref))
                ulook = self._view_center(upos, ufwd, d_user)
                self._trk = {"pos": upos, "look": ulook, "yaw": yaw, "room": house.room_of(*xy), "returning": True}
        room = house.room_of(*xy)
        bounds = house.ROOMS[room][1] if room else (0.0, 0.0, HOUSE_W, HOUSE_H)
        dt = TRACK_EVERY_STEPS * getattr(self.nao, "dt", 16) / 1000.0
        trk = self._trk
        if trk is None or trk["room"] != room:
            cut = True
        if cut:
            smooth_yaw = yaw
        else:
            smooth_yaw = trk["yaw"]
            err = _wrap_deg(yaw - smooth_yaw)
            if upright and abs(err) > YAW_DEADBAND_DEG:  # a lying or falling torso does not swing the camera
                smooth_yaw = _wrap_deg(smooth_yaw + err * smoothing_alpha(dt, TAU_YAW))
        focus = None
        if self.focus_fn is not None:
            try: focus = self.focus_fn()
            except Exception: focus = None
        cleaning = getattr(self.nao, "brush_mode", "off") not in (None, "off")
        pos, look, kind = task_framing(xy, smooth_yaw, focus, bounds, self.zoom_scale, cleaning=cleaning)
        returning = bool(trk and trk.get("returning"))
        if not cut and math.dist(pos, trk["pos"]) > CUT_DISTANCE and not returning:
            cut = True
        if not cut:
            a_pos, a_look = smoothing_alpha(dt, TAU_POS), smoothing_alpha(dt, TAU_LOOK)
            step = [(pos[i] - trk["pos"][i]) * a_pos for i in range(3)]
            n = math.sqrt(sum(v * v for v in step)); cap = MAX_CAM_SPEED * dt
            if n > cap: step = [v * cap / n for v in step]
            glide = [trk["pos"][i] + step[i] for i in range(3)]
            if not returning and math.hypot(glide[0] - xy[0], glide[1] - xy[1]) < GLIDE_MIN_DIST < math.hypot(pos[0] - xy[0], pos[1] - xy[1]):
                cut = True                 # the glide would pass right by the robot (doorway): cut to the new framing instead
            else:
                pos = glide
                look = [trk["look"][i] + (look[i] - trk["look"][i]) * a_look for i in range(3)]
        target = task_framing(xy, smooth_yaw, focus, bounds, self.zoom_scale, cleaning=cleaning)[0]
        returning = returning and not cut and math.dist(pos, target) > 0.05     # the glide back has not arrived yet
        self._trk = {"pos": pos, "look": look, "yaw": smooth_yaw, "room": room, "returning": returning}   # before the fit
        if upright:
            # a camera pushed close by a wall comes down rather than tilting steeply: the line to the robot's mid-height stays
            # at most PITCH_MAX_DEG (live 2026-12-05: 2.8 % of samples steeper than 45 deg, up to 70, beside the kitchen wall)
            hd = math.hypot(pos[0] - xy[0], pos[1] - xy[1])
            z_max = sum(ROBOT_SPAN_Z) / 2 + hd * math.tan(math.radians(PITCH_MAX_DEG))
            pos = [pos[0], pos[1], max(0.6, min(pos[2], z_max))]
        look, fov = fit_robot(pos, look, xy) if upright else (look, TRACK_FOV)
        if abs(fov - getattr(self, "_fov", TRACK_FOV)) > 0.01 or cut:
            self._set_fov(fov); self._fov = fov
        self._set_vec("position", pos)
        self._set_rot("orientation", look_at_rotation(pos, look))
        self._look = list(look)
        if cut or not self.track_log or self.track_log[-1]["kind"] != kind:
            self.track_log.append({"kind": kind, "cut": bool(cut), "room": room}); del self.track_log[:-50]
        return {"kind": kind, "pos": pos, "look": look, "cut": cut}

    # ---- modes ----
    def overview(self):
        """Angled bird's-eye of the whole house (not straight-down) so the NAO and furniture are recognisable 3-D objects."""
        if not self.available(): return self._record("overview", ok=False, reason="no viewpoint node")
        self.track_stop(); self._clear_follow()
        pos, rot = overview_pose()
        self._set_vec("position", pos); self._set_rot("orientation", rot)
        self._look = [HOUSE_CENTER[0], HOUSE_CENTER[1], 0.4]
        return self._record("overview", ok=True, position=pos)

    def free(self):
        """Free camera: ORBIT stops moving the view (no tracking, no built-in follow) and the Webots mouse controls have it alone:
        left drag rotates around the object clicked, right drag pans the scene, the wheel (or middle-button drag) zooms. Command zooms keep the view direction (line of sight). Stays until another camera mode is chosen."""
        if not self.available(): return self._record("free", ok=False, reason="no viewpoint node")
        self.track_stop(); self._clear_follow()
        pos, fwd = self._current_pose()
        self._written = {"pos": pos, "fwd": fwd}; self._free_view = True
        return self._record("free", ok=True, position=pos)

    def reset(self):
        """Restore the saved straight-down overview exactly as stored in the world file (the restorable default)."""
        if not self.available(): return self._record("reset", ok=False, reason="no viewpoint node")
        self.track_stop(); self._clear_follow()
        self._set_vec("position", OVERVIEW_SAVED["position"]); self._set_rot("orientation", OVERVIEW_SAVED["orientation"])
        return self._record("reset", ok=True, position=list(OVERVIEW_SAVED["position"]))

    def follow(self, ftype="Tracking Shot", smoothness=0.4, focus_fn=None):
        """Follow the robot's working direction with the task-aware tracker. (Webots' built-in Tracking Shot only translated
        with the robot, so after a turn it showed the robot's back or face instead of where it was going.)"""
        if not self.available(): return self._record("follow", ok=False, reason="no viewpoint node")
        if not self._robot_xy(): return self._record("follow", ok=False, reason="no robot pose")
        r = self.track_start(focus_fn if focus_fn is not None else self.focus_fn)
        return self._record("follow", ok=r.get("ok", False), builtin=False, tracker="task-aware", zoom_scale=self.zoom_scale)

    def _interior_camera_pos(self, subject_xy, dist, min_h, margin=0.6, bounds=(0, 0, HOUSE_W, HOUSE_H)):
        """Place the camera toward the centre of the given room or house bounds."""
        sx, sy = subject_xy
        x0, y0, x1, y1 = bounds
        cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
        dx, dy = cx - sx, cy - sy
        n = math.hypot(dx, dy)
        if n < 1e-6:                                     # subject is at the centre: fall back to a fixed SW three-quarter bearing
            dx, dy, n = math.cos(math.radians(215)), math.sin(math.radians(215)), 1.0
        ux, uy = dx / n, dy / n
        px, py = sx + ux * dist, sy + uy * dist
        px = min(x1 - margin, max(x0 + margin, px))
        py = min(y1 - margin, max(y0 + margin, py))
        return [px, py, max(MIN_CAM_H, min_h)]

    def closeup(self):
        """Static three-quarter shot of the NAO, with the camera placed inside its room when known."""
        if not self.available(): return self._record("closeup", ok=False, reason="no viewpoint node")
        self.track_stop(); self._clear_follow()
        p = self._robot_xy()
        if not p: return self._record("closeup", ok=False, reason="no robot pose")
        room = house.room_of(*p)
        bounds = house.ROOMS[room][1] if room else (0, 0, HOUSE_W, HOUSE_H)
        pos = self._interior_camera_pos(p, dist=1.8, min_h=MIN_CAM_H, bounds=bounds)
        self._aim(pos, [p[0], p[1], 0.3])
        return self._record("closeup", ok=True, position=pos, target=[round(p[0], 3), round(p[1], 3)])

    def human(self):
        """Frame the animated human actor (DEF ORBIT_HUMAN) so its FACE/front is visible, from inside the room (never behind a wall).
        Static three-quarter shot. ok:False if no human node in the world."""
        if not self.available(): return self._record("human", ok=False, reason="no viewpoint node")
        hp = self._human_xy()
        if hp is None: return self._record("human", ok=False, reason=f"no {HUMAN_DEF} node in the loaded world")
        self.track_stop(); self._clear_follow()
        yaw = self._human_yaw()
        # Prefer a frontal three-quarter view so eyes/nose/mouth are seen; fall back to the interior-facing placement if yaw unknown.
        if yaw is not None:
            pos = self._frontal_camera_pos(hp, yaw, dist=2.6, min_h=2.4)
            framing = "frontal"
        else:
            pos = self._interior_camera_pos(hp, dist=2.6, min_h=2.4)
            framing = "interior"
        # look at head/chest height (human origin z ~1.27; head ~1.7); aim a bit high so the face is centred, not the floor
        self._aim(pos, [hp[0], hp[1], 1.5])
        return self._record("human", ok=True, position=pos, target=[round(hp[0], 3), round(hp[1], 3)], framing=framing,
                            yaw_deg=(round(math.degrees(yaw), 1) if yaw is not None else None))

    def target(self, target_xy):
        """Frame the NAO and a target together (both visible where practical). Static, computed from verified positions."""
        if not self.available(): return self._record("target", ok=False, reason="no viewpoint node")
        self._clear_follow()
        p = self._robot_xy()
        if not p: return self._record("target", ok=False, reason="no robot pose")
        self.track_stop()
        span = math.hypot(target_xy[0] - p[0], target_xy[1] - p[1])
        room = house.room_of(*p)
        if span <= FOCUS_MAX_SPAN and room == house.room_of(*target_xy):
            # same room and near: the work framing (robot, target and the space between them, from inside the room)
            st = self._robot_state()
            pos, look, kind = task_framing(p, st[1] if st else 0.0, tuple(target_xy), house.ROOMS[room][1], self.zoom_scale)
        else:
            # far apart: a raised three-quarter view over both, high enough to clear the walls, tilt within the static limit
            look = [(p[0] + target_xy[0]) / 2, (p[1] + target_xy[1]) / 2, 0.3]
            dist = min(12.0, max(4.0, span * 0.9 + 2.0))
            pos = [min(HOUSE_W - 0.6, max(0.6, look[0] - dist * 0.6)), min(HOUSE_H - 0.6, max(0.6, look[1] - dist * 0.6)),
                   max(MIN_CAM_H, min(12.0, dist * 0.9))]
            pos, kind = _static_pitch_limit(pos, look, (-1.0, -1.0)), "raised"
        self._aim(pos, look)
        return self._record("target", ok=True, target=list(target_xy), framing=kind)

    def demo(self):
        """Demo framing = built-in follow (so the walking robot stays centred) + the HUD labels are driven by the trial/executor."""
        r = self.follow(ftype="Tracking Shot", smoothness=0.5)
        r["mode"] = "demo"; self.mode = "demo"; return r

    def zoom(self, amount="in", at=None):
        """Dolly the camera along its view axis toward / away from the current look-at point. `amount`:
            "in"  -> move ZOOM_STEP closer   "out" -> move ZOOM_STEP further
            a positive number -> multiply the current distance by that factor (e.g. 0.5 = twice as close, 2.0 = twice as far).
        Distance is clamped to [ZOOM_DIST_MIN, ZOOM_DIST_MAX]; below MIN_CAM_H the camera keeps that height and closes in horizontally, gliding over ZOOM_FRAMES frames. Does NOT change FOV.
        at=(x, y[, z]): zoom toward that world point and keep it where it is in the image (orientation unchanged, the camera
        moves on the line through the point), as a mouse-wheel zoom at the cursor does. Ends tracking."""
        if not self.available(): return self._record("zoom", ok=False, reason="no viewpoint node")
        if at is not None:
            return self._zoom_at(amount, at)
        if self.tracking:                                # tracking: zoom changes the tracking distance (bounded)
            factor = self._zoom_factor(amount)
            if factor is None:
                return self._record("zoom", ok=False, reason=f"invalid zoom amount {amount!r}: use 'in', 'out' or a positive number")
            before = self.zoom_scale
            self.zoom_scale = max(ZOOM_SCALE_MIN, min(ZOOM_SCALE_MAX, self.zoom_scale * factor))
            return self._record("zoom", ok=True, amount=amount, tracking=True, zoom_scale_before=round(before, 3),
                                zoom_scale=round(self.zoom_scale, 3), clamped=abs(self.zoom_scale - before * factor) > 1e-9)
        self._clear_follow()
        pos = self._get_vec("position")
        if pos is None: return self._record("zoom", ok=False, reason="viewpoint has no position field")
        if self.user_moved():                            # the user turned or moved the view: zoom on what is in the image now,
            upos, ufwd = self._adopt_user_view()         # along the line of sight, as the mouse wheel does (no lift, no re-aim)
            return self._zoom_at(amount, self._view_center(upos, ufwd, math.dist(upos, self._look) if self._look else None))
        if self._free_view:                              # still the user's (or an anchored) view: keep its direction
            cpos, cfwd = self._current_pose()
            if cpos is not None and cfwd is not None:
                return self._zoom_at(amount, self._view_center(cpos, cfwd, math.dist(cpos, self._look) if self._look else None))
        look = self._current_look()
        if look is None: return self._record("zoom", ok=False, reason="no look-at reference (no robot pose)")
        vx, vy, vz = (pos[i] - look[i] for i in range(3))
        dist = math.sqrt(vx * vx + vy * vy + vz * vz)
        if dist < 1e-6:
            return self._record("zoom", ok=False, reason="camera is at the look-at point")
        factor = self._zoom_factor(amount)
        if factor is None:
            return self._record("zoom", ok=False, reason=f"invalid zoom amount {amount!r}: use 'in', 'out' or a positive number")
        new_dist = max(ZOOM_DIST_MIN, min(ZOOM_DIST_MAX, dist * factor))
        ux, uy, uz = vx / dist, vy / dist, vz / dist
        # Crane-style dolly: along the view axis, and once the camera reaches MIN_CAM_H it keeps that height and closes in
        # horizontally. The move glides over a few rendered frames, re-aimed at the subject each frame, so the tilt changes
        # gradually instead of snapping (the old one-frame clamp-and-re-aim made the view jump).
        new_pos = [look[i] + (ux, uy, uz)[i] * new_dist for i in range(3)]
        if new_pos[2] < MIN_CAM_H:
            new_pos[2] = MIN_CAM_H
        new_pos = _static_pitch_limit(new_pos, look, (ux, uy))
        d_new = math.dist(new_pos, look)
        if (factor < 1.0 and d_new >= dist - 1e-6) or (factor > 1.0 and d_new <= dist + 1e-6):
            # the height and tilt limits leave no closer (further) framing: stay, never move the opposite way
            return self._record("zoom", ok=True, amount=amount, factor=round(factor, 4), distance_before=round(dist, 3),
                                distance_after=round(dist, 3), position=pos, clamped=True)
        frames = ZOOM_FRAMES if self.sup is not None else 1
        for k in range(1, frames + 1):
            t = k / frames; t = t * t * (3 - 2 * t)
            step_pos = [pos[i] + (new_pos[i] - pos[i]) * t for i in range(3)]
            self._set_vec("position", step_pos); self._set_rot("orientation", look_at_rotation(step_pos, look))
            if k < frames: self.render(1)
        return self._record("zoom", ok=True, amount=amount, factor=round(factor, 4),
                            distance_before=round(dist, 3), distance_after=round(math.dist(new_pos, look), 3), position=new_pos)

    def _zoom_at(self, amount, at):
        try:
            anchor = [float(at[0]), float(at[1]), float(at[2]) if len(at) > 2 else 0.3]
        except (TypeError, ValueError, IndexError):
            return self._record("zoom", ok=False, reason=f"invalid zoom point {at!r}: give [x, y] or [x, y, z] in metres")
        factor = self._zoom_factor(amount)
        if factor is None:
            return self._record("zoom", ok=False, reason=f"invalid zoom amount {amount!r}: use 'in', 'out' or a positive number")
        self.track_stop(); self._clear_follow()
        pos, rot = self._get_vec("position"), self._get_rot()
        if pos is None: return self._record("zoom", ok=False, reason="viewpoint has no position field")
        new_pos, d0, d1 = anchored_dolly(pos, anchor, factor)
        if d0 < 1e-6: return self._record("zoom", ok=False, reason="camera is at the zoom point")
        frames = ZOOM_FRAMES if self.sup is not None else 1
        for k in range(1, frames + 1):                     # glide; the orientation is left exactly as it is
            t = k / frames; t = t * t * (3 - 2 * t)
            self._set_vec("position", [pos[i] + (new_pos[i] - pos[i]) * t for i in range(3)])
            if k < frames: self.render(1)
        if rot: self._remember(fwd=view_forward(rot))
        self._look = anchor; self._free_view = True
        return self._record("zoom", ok=True, amount=amount, factor=round(factor, 4), anchor=[round(v, 3) for v in anchor],
                            distance_before=round(d0, 3), distance_after=round(d1, 3), position=new_pos,
                            clamped=abs(d1 - d0 * factor) > 1e-6)

    def _zoom_factor(self, amount):
        if isinstance(amount, str):
            a = amount.strip().lower()
            if a in ("in", "closer", "+"): return 1.0 / ZOOM_STEP
            if a in ("out", "further", "farther", "-"): return ZOOM_STEP
            try: amount = float(a)
            except ValueError: return None
        try:
            f = float(amount)
        except (TypeError, ValueError):
            return None
        return f if f > 0 else None

    def _current_look(self):
        """Look-at point for a dolly: the point the CURRENT framing is aimed at (remembered by `_aim`), so zooming a human/target shot
        stays on that subject. Falls back to the robot, then the human, then the house centre."""
        if self._look is not None: return list(self._look)
        p = self._robot_xy()
        if p is not None: return [p[0], p[1], 0.3]
        hp = self._human_xy()
        if hp is not None: return [hp[0], hp[1], 0.9]
        return [HOUSE_CENTER[0], HOUSE_CENTER[1], 0.4]

    # ---- helpers ----
    def _robot_name(self):
        try:
            nf = self.nao.node.getField("name")
            return nf.getSFString() if nf else "orbit_nao"
        except Exception:
            return "orbit_nao"

    def _robot_xy(self):
        try:
            p = self.nao.node.getPosition(); return (p[0], p[1])
        except Exception:
            return None

    def _human_xy(self):
        try:
            if self.sup is None: return None
            node = self.sup.getFromDef(HUMAN_DEF)
            if node is None: return None
            p = node.getPosition(); return (p[0], p[1])
        except Exception:
            return None

    def _human_yaw(self):
        """The human's facing yaw in radians (rotation about +z), or None. Used to frame the FACE (camera in front of the figure)."""
        try:
            if self.sup is None: return None
            node = self.sup.getFromDef(HUMAN_DEF)
            if node is None: return None
            # read the orientation matrix and recover yaw of the local +x axis in the world XY plane
            o = node.getOrientation()           # 3x3 row-major; column 0 is the world direction of local +x
            if o and len(o) >= 7:
                return math.atan2(o[3], o[0])   # atan2(R[1][0], R[0][0])
        except Exception:
            return None
        return None

    def _frontal_camera_pos(self, subject_xy, yaw, dist, min_h, margin=0.6, offset_deg=30.0):
        """Place the camera roughly IN FRONT of a subject that faces `yaw` (so the face/front is seen), offset by `offset_deg` for a
        three-quarter angle, then clamp inside the house footprint. Falls back to the interior placement if the frontal spot would be
        pushed outside the house by clamping (which would otherwise hide the face again)."""
        sx, sy = subject_xy
        b = yaw + math.radians(offset_deg)              # a bit to the subject's left-front for a three-quarter view
        px, py = sx + dist * math.cos(b), sy + dist * math.sin(b)
        cpx = min(HOUSE_W - margin, max(margin, px))
        cpy = min(HOUSE_H - margin, max(margin, py))
        # if clamping moved us a lot, the frontal spot was outside a wall; try the opposite three-quarter side
        if math.hypot(cpx - px, cpy - py) > 0.25:
            b2 = yaw - math.radians(offset_deg)
            px2, py2 = sx + dist * math.cos(b2), sy + dist * math.sin(b2)
            cpx2 = min(HOUSE_W - margin, max(margin, px2)); cpy2 = min(HOUSE_H - margin, max(margin, py2))
            if math.hypot(cpx2 - px2, cpy2 - py2) <= math.hypot(cpx - px, cpy - py):
                cpx, cpy = cpx2, cpy2
        return [cpx, cpy, max(MIN_CAM_H, min_h)]

    def _record(self, mode, ok=True, **kw):
        self.mode = mode if ok else self.mode
        self.last = {"mode": mode, "ok": ok, **kw}
        return self.last

    def render(self, frames=8):
        """Advance the EXISTING controller a few steps so a viewpoint change is rendered before a screenshot. This uses the one
        Supervisor we already have (no second controller, no second loop); stepping with no motor command does not move the robot."""
        if self.sup is None: return False
        try:
            for _ in range(max(1, frames)): self.nao.step()
            return True
        except Exception:
            return False
