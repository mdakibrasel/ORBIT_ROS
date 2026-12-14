"""Code checks for the viewpoint math (NO Webots). The live camera modes are verified by @pytest.mark.live checks under Webots."""
import math, unittest
from orbit_ros.nao import viewpoint as vp


def _apply(rot, v):
    """Rotate vector v by an axis-angle rot = [ax,ay,az,angle] (Rodrigues)."""
    ax, ay, az, ang = rot
    n = math.sqrt(ax*ax + ay*ay + az*az) or 1.0
    k = [ax/n, ay/n, az/n]
    c, s = math.cos(ang), math.sin(ang)
    dot = k[0]*v[0] + k[1]*v[1] + k[2]*v[2]
    cross = [k[1]*v[2]-k[2]*v[1], k[2]*v[0]-k[0]*v[2], k[0]*v[1]-k[1]*v[0]]
    return [v[i]*c + cross[i]*s + k[i]*dot*(1-c) for i in range(3)]


class TestLookAt(unittest.TestCase):
    def test_local_x_points_at_target(self):
        # the viewpoint looks along its local +x; after the rotation, +x must point from pos toward target
        pos, target = [0.0, 0.0, 3.0], [2.0, 1.0, 0.0]
        rot = vp.look_at_rotation(pos, target)
        fwd = _apply(rot, [1.0, 0.0, 0.0])
        want = [target[i] - pos[i] for i in range(3)]
        wn = math.sqrt(sum(w*w for w in want)); want = [w/wn for w in want]
        for a, b in zip(fwd, want):
            self.assertAlmostEqual(a, b, places=5)

    def test_identity_when_looking_along_x(self):
        rot = vp.look_at_rotation([0, 0, 0], [1, 0, 0])
        self.assertAlmostEqual(rot[3], 0.0, places=6)   # no rotation needed

    def test_follow_pose_looks_at_robot(self):
        pos, rot = vp.follow_pose((4.0, 3.0))
        fwd = _apply(rot, [1.0, 0.0, 0.0])
        want = [4.0 - pos[0], 3.0 - pos[1], 0.35 - pos[2]]
        wn = math.sqrt(sum(w*w for w in want)); want = [w/wn for w in want]
        for a, b in zip(fwd, want):
            self.assertAlmostEqual(a, b, places=5)
        self.assertGreater(pos[2], 1.0)   # camera is above the floor

    def test_overview_is_top_down(self):
        # the SAVED/reset view (stored in the world file, restored by reset()) is the straight-down overview
        self.assertEqual(vp.OVERVIEW["position"], [5.0, 4.0, 24.0])
        self.assertEqual(vp.OVERVIEW_SAVED["position"], [5.0, 4.0, 24.0])

    def test_adaptive_overview_is_angled_above_floor(self):
        # Phase 16: the adaptive overview() framing is an angled bird's-eye (not straight-down) so the NAO reads as a 3-D object
        pos, rot = vp.overview_pose()
        self.assertGreaterEqual(pos[2], vp.MIN_CAM_H)
        self.assertNotAlmostEqual(rot[3], 1.5708, places=2)   # differs from the straight-down saved view

    def test_overview_fits_house_in_live_viewport(self):
        pos, rot = vp.overview_pose()
        forward = _apply(rot, [1, 0, 0])
        right = _apply(rot, [0, 1, 0])
        up = _apply(rot, [0, 0, 1])
        tan_horizontal = math.tan(0.785398 / 2)
        tan_vertical = tan_horizontal * 627 / 1314
        for x in (0, vp.HOUSE_W):
            for y in (0, vp.HOUSE_H):
                for z in (0, vp.WALL_H):
                    delta = [x - pos[0], y - pos[1], z - pos[2]]
                    depth = sum(a * b for a, b in zip(delta, forward))
                    with self.subTest(x=x, y=y, z=z):
                        self.assertGreater(depth, 0)
                        self.assertLess(abs(sum(a * b for a, b in zip(delta, right))) / depth, tan_horizontal)
                        self.assertLess(abs(sum(a * b for a, b in zip(delta, up))) / depth, tan_vertical)


if __name__ == "__main__":
    unittest.main()


class _Field:
    def __init__(self, value): self.value = list(value)
    def getSFVec3f(self): return list(self.value)
    def setSFVec3f(self, v): self.value = list(v)
    def setSFRotation(self, v): self.value = list(v)


class _Node:
    def __init__(self): self.fields = {"position": _Field([0.0, 0.0, 6.0]), "orientation": _Field([0, 0, 1, 0])}
    def getField(self, name): return self.fields.get(name)


class _Sup:
    def __init__(self): self.node = _Node()
    def getFromDef(self, name): return self.node if name == "ORBIT_VIEW" else None


class _Nao:
    def __init__(self): self.sup, self.steps = _Sup(), 0
    def step(self): self.steps += 1


class TestZoom(unittest.TestCase):
    def test_zoom_in_glides_closer_without_dropping_below_the_height_limit(self):
        nao = _Nao(); view = vp.Viewpoint(nao); look = [3.0, 0.0, 0.3]; view._look = look
        last = math.dist(view._get_vec("position"), look)
        for _ in range(3):
            self.assertTrue(view.zoom("in")["ok"])
            now = math.dist(view._get_vec("position"), look)
            self.assertLess(now, last); last = now
        for _ in range(20): view.zoom("in")
        pos = view._get_vec("position")
        self.assertGreaterEqual(pos[2], vp.MIN_CAM_H - 1e-6)
        self.assertGreaterEqual(math.dist(pos, look), vp.ZOOM_DIST_MIN - 1e-6)
        self.assertEqual(view._vp.fields["orientation"].value, list(vp.look_at_rotation(pos, look)))   # still aimed at the subject
        self.assertGreater(nao.steps, 0)                          # rendered in between: a glide, not a jump


def _pitch_deg(pos, look):
    return math.degrees(math.atan2(pos[2] - look[2], math.hypot(pos[0] - look[0], pos[1] - look[1])))


class TestZoomNeverLooksStraightDown(unittest.TestCase):
    def test_repeated_zoom_in_keeps_the_tilt_limited(self):
        # regression: closing in at the height limit slid the camera over the subject until it looked straight at the floor
        nao = _Nao(); view = vp.Viewpoint(nao); look = [3.0, 0.0, 0.3]; view._look = look
        for _ in range(25): view.zoom("in")
        pos = view._get_vec("position")
        self.assertLessEqual(_pitch_deg(pos, look), vp.STATIC_PITCH_MAX_DEG + 1e-6)
        self.assertGreater(math.hypot(pos[0] - look[0], pos[1] - look[1]), 1.0)


class _MovingNao(_Nao):
    """A robot pose the tracker reads like WebotsNao.node (position + row-major orientation)."""
    dt = 16

    def __init__(self, x, y, yaw_deg, up=1.0):
        super().__init__(); self.view_hook = None; self.set(x, y, yaw_deg, up)
        self.node = self

    def set(self, x, y, yaw_deg, up=1.0):
        a = math.radians(yaw_deg); self.p = [x, y, 0.31]
        self.R = [math.cos(a), -math.sin(a), 0, math.sin(a), math.cos(a), 0, 0, 0, up]

    def getPosition(self): return list(self.p)
    def getOrientation(self): return list(self.R)


class TestTaskFraming(unittest.TestCase):
    def _check(self, xy, yaw, focus=None):
        from orbit_ros.nao import house
        room = house.room_of(*xy)
        bounds = house.ROOMS[room][1]
        pos, look, kind = vp.task_framing(xy, yaw, focus, bounds)
        if kind.endswith("above_walls"):
            self.assertGreaterEqual(pos[2], vp.MIN_CAM_H); return kind
        x0, y0, x1, y1 = bounds
        self.assertTrue(x0 <= pos[0] <= x1 and y0 <= pos[1] <= y1, (xy, yaw, pos))      # inside the robot's room
        self.assertFalse(house.blocks_view(pos[0], pos[1], xy[0], xy[1]))                  # robot in clear sight
        self.assertLess(pos[2], vp.WALL_H)                                                  # below the walls, inside
        p = _pitch_deg(pos, look)
        self.assertTrue(vp.PITCH_MIN_DEG - 1e-6 <= p <= vp.PITCH_MAX_DEG + 1e-6, p)
        # the robot is inside the horizontal view (tracking fov TRACK_FOV)
        to_look = math.atan2(look[1] - pos[1], look[0] - pos[0]); to_robot = math.atan2(xy[1] - pos[1], xy[0] - pos[0])
        self.assertLess(abs(vp._wrap_deg(math.degrees(to_robot - to_look))), math.degrees(vp.TRACK_FOV / 2))
        # vertically: the measured 1314x627 view with fov 0.785 rad leaves +-11.2 deg; the robot's feet and head must fit
        half_v = math.degrees(math.atan(math.tan(vp.TRACK_FOV / 2) * 627 / 1314))
        for z in (0.0, 0.57):
            self.assertLess(abs(_pitch_deg(pos, [xy[0], xy[1], z]) - p), half_v, (xy, yaw, z))
        return kind

    def test_walking_view_from_every_room_and_heading(self):
        from orbit_ros.nao import house
        inside = 0
        for room, entry in house.ROOMS.items():
            b = entry[1]
            cx, cy = (b[0] + b[2]) / 2, (b[1] + b[3]) / 2
            for dx, dy in ((0, 0), (-0.8, -0.6), (0.8, 0.6)):
                for yaw in range(0, 360, 30):
                    kind = self._check((cx + dx, cy + dy), yaw)
                    inside += kind == "walk"
        self.assertGreater(inside, 0.8 * 4 * 3 * 12)          # nearly always a view from inside the room

    def test_walking_view_looks_where_the_robot_is_heading(self):
        pos, look, _ = vp.task_framing((4.8, 3.1), 0.0)
        self.assertLess(pos[0], 4.8); self.assertGreater(look[0], 4.8)    # camera behind, looking ahead

    def test_work_view_frames_robot_and_box_together(self):
        from orbit_ros.nao import house
        for number, room, tx, ty in house.TABLES:
            yaw = house.TABLE_FACING[number]
            a = math.radians(yaw)
            robot = (tx - 0.55 * math.cos(a), ty - 0.55 * math.sin(a))
            if house.room_of(*robot) != room: continue
            pos, look, kind = vp.task_framing(robot, yaw, (tx, ty), house.ROOMS[room][1])
            self.assertIn(kind, ("work", "work_above_walls"))
            self.assertLess(math.dist(look[:2], ((robot[0] + tx) / 2, (robot[1] + ty) / 2)), 1e-6)
            half_v = math.degrees(math.atan(math.tan(vp.TRACK_FOV / 2) * 627 / 1314))
            centre = _pitch_deg(pos, look)
            for point in ((robot[0], robot[1], 0.0), (robot[0], robot[1], 0.57), (tx, ty, 0.40)):
                self.assertLess(abs(_pitch_deg(pos, point) - centre), half_v, (number, point))

    def test_far_focus_is_ignored(self):
        _, _, kind = vp.task_framing((1.0, 1.0), 0.0, (8.0, 7.0))
        self.assertTrue(kind.startswith("walk"))


class TestSmoothTracking(unittest.TestCase):
    def _tracker(self, x=4.8, y=3.1, yaw=0.0):
        nao = _MovingNao(x, y, yaw); view = vp.Viewpoint(nao)
        self.assertTrue(view.track_start()["ok"]); return nao, view

    def test_turn_in_place_moves_the_camera_smoothly(self):
        nao, view = self._tracker()
        cap = vp.MAX_CAM_SPEED * vp.TRACK_EVERY_STEPS * nao.dt / 1000.0
        last = view._get_vec("position")
        for k in range(1, 61):                                 # a 90-degree turn over ~3.8 s of updates
            nao.set(4.8, 3.1, min(90.0, k * 4.0))
            r = view.track_update()
            self.assertFalse(r["cut"])
            now = view._get_vec("position")
            self.assertLessEqual(math.dist(now, last), cap + 1e-9); last = now
        for _ in range(150): view.track_update()             # settle
        pos, look, _ = vp.task_framing((4.8, 3.1), view._trk["yaw"])
        self.assertLess(abs(vp._wrap_deg(view._trk["yaw"] - 90.0)), vp.YAW_DEADBAND_DEG + 0.5)

    def test_gait_sway_does_not_shake_the_camera(self):
        nao, view = self._tracker()
        for _ in range(100): view.track_update()
        settled = view._get_vec("position")
        for k in range(60):
            nao.set(4.8, 3.1, 4.0 * math.sin(k))               # +-4 deg of heading sway while walking in place
            view.track_update()
        self.assertLess(math.dist(view._get_vec("position"), settled), 1e-6)

    def test_lying_torso_does_not_swing_the_view(self):
        nao, view = self._tracker()
        for _ in range(50): view.track_update()
        nao.set(4.8, 3.1, 120.0, up=0.0)                     # fallen: orientation-derived yaw is meaningless
        for _ in range(50): view.track_update()
        self.assertLess(abs(view._trk["yaw"]), 1e-6)

    def test_room_change_is_a_cut_not_a_glide_through_a_wall(self):
        nao, view = self._tracker(4.8, 3.1, 90.0)
        nao.set(1.5, 6.0, 90.0)                                # now in another room
        self.assertTrue(view.track_update()["cut"])

    def test_zoom_while_tracking_is_bounded(self):
        nao, view = self._tracker()
        for _ in range(20): view.zoom("in")
        self.assertAlmostEqual(view.zoom_scale, vp.ZOOM_SCALE_MIN)
        for _ in range(20): view.zoom("out")
        self.assertAlmostEqual(view.zoom_scale, vp.ZOOM_SCALE_MAX)

    def test_manual_mode_stops_tracking_and_hold_pauses_it(self):
        nao, view = self._tracker()
        view.hold(); before = view._get_vec("position"); nao.set(5.5, 3.1, 0.0)
        self.assertIsNone(view.track_update()); self.assertEqual(view._get_vec("position"), before)
        view.release(); self.assertTrue(view.track_update()["cut"])
        view.closeup(); self.assertFalse(view.tracking); self.assertIsNone(nao.view_hook)


class TestCleaningFraming(unittest.TestCase):
    def test_brush_and_robot_both_in_view_at_a_natural_angle(self):
        from orbit_ros.nao import house
        half_v = math.degrees(math.atan(math.tan(vp.TRACK_FOV / 2) * 627 / 1314))
        for yaw in range(0, 360, 45):
            xy = (4.8, 3.1)
            pos, look, kind = vp.task_framing(xy, yaw, None, house.ROOMS["living_room"][1], cleaning=True)
            self.assertEqual(kind, "clean")
            centre = _pitch_deg(pos, look)
            self.assertLessEqual(centre, vp.PITCH_MAX_DEG + 1e-6)
            a = math.radians(yaw)
            for along, z in ((0.0, 0.0), (0.0, 0.57), (0.15, 0.0), (0.49, 0.0)):    # feet, head, brush back and front edge
                point = (xy[0] + along * math.cos(a), xy[1] + along * math.sin(a), z)
                self.assertLess(abs(_pitch_deg(pos, point) - centre), half_v, (yaw, along, z))

    def test_tracking_never_looks_down_steeper_than_the_limit(self):
        from orbit_ros.nao import house
        for room, entry in house.ROOMS.items():
            b = entry[1]
            for yaw in range(0, 360, 30):
                for clean in (False, True):
                    pos, look, kind = vp.task_framing(((b[0] + b[2]) / 2, (b[1] + b[3]) / 2), yaw, None, b, cleaning=clean)
                    if not kind.endswith("above_walls"):
                        self.assertLessEqual(_pitch_deg(pos, look), vp.PITCH_MAX_DEG + 1e-6)


class TestFrameFit(unittest.TestCase):
    """fit_robot: a wall-clamped camera ~1 m from the robot still shows feet and head (live 2026-12-05 failure poses)."""
    def _inside(self, pos, look, robot_xy, fov):
        dx, dy, dz = (look[i] - pos[i] for i in range(3))
        yaw, pitch = math.degrees(math.atan2(dy, dx)), math.degrees(math.atan2(-dz, math.hypot(dx, dy)))
        h_half = math.degrees(fov / 2); v_half = math.degrees(math.atan(math.tan(fov / 2) * vp.VIEW_ASPECT))
        for z in vp.ROBOT_SPAN_Z:
            vx, vy, vz = robot_xy[0] - pos[0], robot_xy[1] - pos[1], z - pos[2]
            az = vp._wrap_deg(math.degrees(math.atan2(vy, vx)) - yaw)
            el = math.degrees(math.atan2(-vz, math.hypot(vx, vy))) - pitch
            if abs(az) > h_half or abs(el) > v_half: return False
        return True

    def test_live_failure_poses_are_fixed(self):
        # camera at the east wall / kitchen wall, robot ~1 m away, look 0.4 m ahead on the floor (as task_framing aims)
        for pos, robot, yaw in (([4.632, 4.8, 1.124], (4.3, 5.55), 110.0), ([5.7, 3.263, 1.24], (4.75, 3.0), 200.0),
                                ([5.7, 4.8, 1.228], (5.0, 5.6), 135.0)):
            look = [robot[0] + 0.4 * math.cos(math.radians(yaw)), robot[1] + 0.4 * math.sin(math.radians(yaw)), 0.2]
            new_look, fov = vp.fit_robot(pos, look, robot)
            self.assertTrue(self._inside(pos, new_look, robot, fov), (pos, robot))
            self.assertLessEqual(fov, vp.FIT_FOV_MAX)

    def test_robot_is_centred_left_of_the_device_overlays(self):
        # live 2026-12-06: idle on the dock the robot stood at 67 % of the width, beside the overlay column (x >= 1120 of 1314)
        W, H = 1314, 627
        for pos, robot, look in (([2.0, 1.0, 1.25], (2.0, 3.0), [2.0, 3.4, 0.2]), ([4.6, 2.4, 1.3], (5.45, 3.45), [5.05, 3.4, 0.2]),
                                 ([5.7, 3.263, 1.24], (4.75, 3.0), [4.4, 2.86, 0.2])):
            new_look, fov = vp.fit_robot(pos, look, robot)
            self.assertEqual(fov, vp.TRACK_FOV)
            rot = vp.look_at_rotation(pos, new_look)
            from tests.nao.test_zoom_interaction import pixel
            xs = [pixel(pos, rot, [robot[0], robot[1], z], W, H, fov)[0] for z in vp.ROBOT_SPAN_Z]
            centre = (max(xs) + min(xs)) / 2
            self.assertAlmostEqual(centre, 1120 / 2, delta=12, msg=(pos, robot, xs))
            self.assertLess(max(xs), 1120)

    def test_doorway_framing_keeps_away_from_the_robot(self):
        # robot just inside the kitchen doorway heading north: "behind" is clamped to the kitchen's south edge
        robot = (4.9, 4.75)
        pos, look, kind = vp.task_framing(robot, 90.0, bounds=(0.0, 4.5, 6.0, 8.0))
        self.assertGreaterEqual(math.hypot(pos[0] - robot[0], pos[1] - robot[1]), vp.GLIDE_MIN_DIST)

