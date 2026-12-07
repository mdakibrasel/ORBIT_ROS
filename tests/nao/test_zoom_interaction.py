"""Zoom in the Webots 3D view (orbit_ros/nao/viewpoint.py), without Webots: the tracker leaves a view the user moved in the
Webots window alone and glides back afterwards; an anchored zoom keeps its point at the same pixel; limits hold."""
import math, unittest
from unittest import mock

from orbit_ros.nao import viewpoint as vp


class _Field:
    def __init__(self, value): self.value = list(value)
    def getSFVec3f(self): return list(self.value)
    def setSFVec3f(self, v): self.value = list(v)
    def getSFRotation(self): return list(self.value)
    def setSFRotation(self, v): self.value = list(v)
    def setSFFloat(self, v): self.value = [float(v)]
    def setSFString(self, v): self.value = [v]


class _Node:
    def __init__(self):
        self.fields = {"position": _Field([2.0, 1.0, 3.0]), "orientation": _Field(vp.look_at_rotation([2.0, 1.0, 3.0], [5.0, 4.0, 0.3])),
                       "fieldOfView": _Field([0.785]), "follow": _Field([""])}
    def getField(self, name): return self.fields.get(name)


class _Sup:
    def __init__(self): self.node = _Node()
    def getFromDef(self, name): return self.node if name == "ORBIT_VIEW" else None


class _Nao:
    dt = 16
    def __init__(self, x=4.8, y=3.1, yaw=0.0):
        self.sup, self.steps, self.view_hook = _Sup(), 0, None; self.node = self; self.set(x, y, yaw)
    def set(self, x, y, yaw):
        a = math.radians(yaw); self.p = [x, y, 0.31]
        self.R = [math.cos(a), -math.sin(a), 0, math.sin(a), math.cos(a), 0, 0, 0, 1.0]
    def getPosition(self): return list(self.p)
    def getOrientation(self): return list(self.R)
    def step(self): self.steps += 1


def pixel(pos, rot, point, width, height, fov):
    """Pinhole projection of a world point for a Webots viewpoint (looks along local +x, +z up; fov is horizontal)."""
    f = vp.view_forward(rot)
    up0 = [0.0, 0.0, 1.0]
    right = [f[1] * up0[2] - f[2] * up0[1], f[2] * up0[0] - f[0] * up0[2], f[0] * up0[1] - f[1] * up0[0]]
    n = math.sqrt(sum(c * c for c in right)); right = [c / n for c in right]
    up = [right[1] * f[2] - right[2] * f[1], right[2] * f[0] - right[0] * f[2], right[0] * f[1] - right[1] * f[0]]
    v = [point[i] - pos[i] for i in range(3)]
    z = sum(v[i] * f[i] for i in range(3)); x = sum(v[i] * right[i] for i in range(3)); y = sum(v[i] * up[i] for i in range(3))
    fx = (width / 2) / math.tan(fov / 2)
    return width / 2 + fx * x / z, height / 2 - fx * y / z


class AnchoredZoomTest(unittest.TestCase):
    OBJECTS = {"table": [6.2, 5.1, 0.75], "box": [3.4, 2.2, 0.8], "floor": [4.0, 3.0, 0.0], "wall_lamp": [7.5, 1.0, 2.0]}
    SCREENS = [(1314, 627), (1920, 1080), (800, 600), (3840, 2160)]

    def test_point_under_the_cursor_stays_at_its_pixel(self):
        for name, point in self.OBJECTS.items():
            for amount in ("in", "out", 0.5, 2.0):
                view = vp.Viewpoint(_Nao())
                pos0, rot0 = view._get_vec("position"), view._get_rot()
                r = view.zoom(amount, at=point)
                self.assertTrue(r["ok"], (name, amount, r))
                pos1, rot1 = view._get_vec("position"), view._get_rot()
                self.assertEqual(rot1, rot0)                                   # no turn, no tilt
                for w, h in self.SCREENS:
                    p0, p1 = pixel(pos0, rot0, point, w, h, 0.785), pixel(pos1, rot1, point, w, h, 0.785)
                    self.assertAlmostEqual(p0[0], p1[0], places=6, msg=(name, amount, w, h))
                    self.assertAlmostEqual(p0[1], p1[1], places=6, msg=(name, amount, w, h))
                d0, d1 = math.dist(pos0, point), math.dist(pos1, point)
                (self.assertLess if amount in ("in", 0.5) else self.assertGreater)(d1, d0)

    def test_limits(self):
        view = vp.Viewpoint(_Nao()); point = self.OBJECTS["table"]
        for _ in range(40): view.zoom("in", at=point)
        self.assertAlmostEqual(math.dist(view._get_vec("position"), point), vp.ANCHOR_MIN_DIST, places=6)
        for _ in range(60): view.zoom("out", at=point)
        self.assertLessEqual(math.dist(view._get_vec("position"), point), vp.ZOOM_DIST_MAX + 1e-6)
        r = view.zoom("out", at=point)
        self.assertTrue(r["ok"]); self.assertTrue(r["clamped"])

    def test_camera_below_the_point_never_goes_under_the_floor(self):
        nao = _Nao(); view = vp.Viewpoint(nao)
        view._set_vec("position", [3.0, 3.0, 0.6])
        for _ in range(30): view.zoom("out", at=[4.0, 3.0, 2.2])
        self.assertGreaterEqual(view._get_vec("position")[2], vp.CAM_FLOOR_Z - 1e-9)

    def test_glide_is_rendered_in_steps(self):
        nao = _Nao(); view = vp.Viewpoint(nao)
        view.zoom("in", at=self.OBJECTS["box"])
        self.assertEqual(nao.steps, vp.ZOOM_FRAMES - 1)

    def test_bad_point_and_amount(self):
        view = vp.Viewpoint(_Nao())
        self.assertFalse(view.zoom("in", at="kitchen")["ok"])
        self.assertFalse(view.zoom("sideways", at=[1, 2])["ok"])
        self.assertTrue(view.zoom("in", at=[4, 3])["ok"])                     # z defaults to 0.3


class UserCameraTest(unittest.TestCase):
    def _tracking(self):
        nao = _Nao(); view = vp.Viewpoint(nao)
        self.assertTrue(view.track_start()["ok"])
        for _ in range(80): view.track_update()                                 # settled
        return nao, view

    def _user_zoom(self, view, factor):
        """What a mouse-wheel step in the Webots window does: the viewpoint moves toward the point under the cursor."""
        pos, rot = view._get_vec("position"), view._get_rot()
        point = view._view_center(pos, vp.view_forward(rot))
        view._vp.fields["position"].value = [point[i] + (pos[i] - point[i]) * factor for i in range(3)]

    def test_float_noise_is_not_a_user_move(self):
        nao, view = self._tracking()
        f = view._vp.fields["position"]; f.value = [v + 1e-7 for v in f.value]
        self.assertFalse(view.user_moved())

    def test_tracker_leaves_the_user_view_alone_then_glides_back(self):
        nao, view = self._tracking()
        clock = [1000.0]
        with mock.patch.object(vp.time, "monotonic", lambda: clock[0]):
            self._user_zoom(view, 0.7)
            user_pos = view._get_vec("position")
            for _ in range(30):                                                 # user still looking; robot walks a bit
                clock[0] += 0.064; nao.set(4.9, 3.1, 0.0)
                r = view.track_update()
                self.assertEqual(r["kind"], "user")
            self.assertEqual(view._get_vec("position"), user_pos)              # not overwritten
            self._user_zoom(view, 0.8); clock[0] += 0.064                      # a second wheel step restarts the wait
            self.assertEqual(view.track_update()["kind"], "user")
            user_pos = view._get_vec("position")
            clock[0] += vp.USER_HOLD_S + 0.1
            scale_before = view.zoom_scale
            cap = vp.MAX_CAM_SPEED * vp.TRACK_EVERY_STEPS * nao.dt / 1000.0
            last = user_pos
            for _ in range(200):
                clock[0] += 0.064
                r = view.track_update()
                self.assertFalse(r["cut"])
                now = view._get_vec("position")
                self.assertLessEqual(math.dist(now, last), cap + 1e-9)         # a glide, not a jump
                last = now
            self.assertLess(view.zoom_scale, scale_before)                      # the user's zoom-in is kept
            self.assertGreaterEqual(view.zoom_scale, vp.ZOOM_SCALE_MIN)
            self.assertNotEqual(view.track_log[-1]["kind"], "user")
            self.assertEqual(view.user_moves, 2)

    def test_command_zoom_after_the_user_turned_the_view_zooms_on_the_new_view(self):
        nao = _Nao(); view = vp.Viewpoint(nao)
        view._aim([2.0, 1.0, 3.0], [5.0, 4.0, 0.3])                            # ORBIT's framing
        view._vp.fields["orientation"].value = vp.look_at_rotation([2.0, 1.0, 3.0], [1.0, 6.0, 0.3])   # user turned to the left
        r = view.zoom("in")
        self.assertTrue(r["ok"])
        moved = [view._get_vec("position")[i] - [2.0, 1.0, 3.0][i] for i in range(2)]
        want = [1.0 - 2.0, 6.0 - 1.0]
        cosang = (moved[0] * want[0] + moved[1] * want[1]) / (math.hypot(*moved) * math.hypot(*want))
        self.assertGreater(cosang, 0.99)                                        # toward the new view, not the old subject

    def test_command_zoom_after_a_user_move_is_a_line_of_sight_dolly(self):
        # live 2026-12-06: a low user view was lifted to the framing height and pushed back by the tilt limit, so "in"
        # ended further away (2.998 -> 3.213 m)
        nao = _Nao(); view = vp.Viewpoint(nao)
        view._aim([2.0, 1.0, 3.0], [5.0, 4.0, 0.3])
        user = [3.6, 2.4, 1.4]; rot = vp.look_at_rotation(user, [5.0, 4.0, 0.3])
        view._vp.fields["position"].value = list(user); view._vp.fields["orientation"].value = list(rot)
        center = view._view_center(user, vp.view_forward(rot))
        for amount, closer in (("in", True), ("out", False)):
            before = view._get_vec("position")
            r = view.zoom(amount)
            after = view._get_vec("position")
            self.assertTrue(r["ok"])
            self.assertEqual(view._get_rot(), list(rot))                        # the view direction is not changed
            self.assertEqual(math.dist(after, center) < math.dist(before, center), closer)
            for w, h in AnchoredZoomTest.SCREENS:                               # the image centre stays the image centre
                px = pixel(after, rot, center, w, h, 0.785)
                self.assertAlmostEqual(px[0], w / 2, delta=0.5); self.assertAlmostEqual(px[1], h / 2, delta=0.5)

    def test_zoom_never_moves_the_opposite_way(self):
        nao = _Nao(); view = vp.Viewpoint(nao)
        for look in ([2.4, 1.3, 0.3], [5.0, 4.0, 0.3], [9.0, 7.0, 0.3]):
            view._aim([2.0, 1.0, 3.0], look)
            for amount in ("in", "in", "in", "out", 0.2, 5.0):
                d0 = math.dist(view._get_vec("position"), view._current_look())
                r = view.zoom(amount); d1 = math.dist(view._get_vec("position"), view._current_look())
                if r["factor"] < 1: self.assertLessEqual(d1, d0 + 1e-6, (look, amount))
                else: self.assertGreaterEqual(d1, d0 - 1e-6, (look, amount))

    def test_no_false_user_move_from_orbit_own_framings(self):
        nao = _Nao(); view = vp.Viewpoint(nao)
        view.closeup(); self.assertFalse(view.user_moved())
        view.zoom("in"); self.assertFalse(view.user_moved())
        view.overview(); self.assertFalse(view.user_moved())


class McpZoomDispatchTest(unittest.TestCase):
    """Live 2026-12-06: camera {zoom: in} through MCP was sent as mode=overview + zoom, so every zoom first reset the view."""
    def _calls(self, args):
        from orbit_ros.nao.mcp_server import HumanoidMcpServer
        from orbit_ros.nao.humanoid import HumanoidSession, FakeNao
        s = HumanoidSession(sim="fake", log_dir=False, memory=False, backend=FakeNao())
        seen = []
        with mock.patch.object(s, "camera", lambda **kw: seen.append(kw) or {"status": "ok"}):
            HumanoidMcpServer(s, "t").call_tool("camera", args)
        return seen[0]

    def test_zoom_alone_keeps_the_current_framing(self):
        self.assertEqual(self._calls({"zoom": "in"})["mode"], "zoom")
        self.assertEqual(self._calls({"zoom": "out", "at": [1, 2]})["at"], [1, 2])

    def test_mode_is_kept_when_given_and_defaults_to_overview(self):
        self.assertEqual(self._calls({"mode": "closeup", "zoom": "in"})["mode"], "closeup")
        self.assertEqual(self._calls({})["mode"], "overview")


class FreeCameraTest(unittest.TestCase):
    """Camera mode 'free' (request 2026-12-06): the user drags, pans and zooms the whole house with the Webots mouse; ORBIT
    never takes the view back until another mode is chosen."""
    def test_free_mode_stops_tracking_and_never_overwrites_the_user(self):
        nao = _Nao(); view = vp.Viewpoint(nao)
        view.track_start()
        self.assertTrue(view.free()["ok"])
        self.assertFalse(view.tracking); self.assertIsNone(nao.view_hook)
        clock = [0.0]
        with mock.patch.object(vp.time, "monotonic", lambda: clock[0]):
            for k in range(300):                                            # a long drag session, far past the tracking hold
                user = [1.0 + 0.01 * k, 2.0 - 0.005 * k, 3.0 + 0.002 * k]     # pan right/down and up
                view._vp.fields["position"].value = list(user)
                clock[0] += 0.5
                self.assertIsNone(view.track_update())
                self.assertEqual(view._get_vec("position"), user)

    def test_zoom_in_free_mode_keeps_the_view_direction(self):
        nao = _Nao(); view = vp.Viewpoint(nao); view.free()
        rot = vp.look_at_rotation([3.0, 1.0, 2.5], [6.0, 5.0, 0.0])
        view._vp.fields["position"].value = [3.0, 1.0, 2.5]; view._vp.fields["orientation"].value = list(rot)
        for amount in ("in", "in", "out"):
            self.assertTrue(view.zoom(amount)["ok"])
            self.assertEqual(view._get_rot(), list(rot))

    def test_chat_view_free_command(self):
        import orbit_chat
        self.assertEqual(orbit_chat.parse_view_command("/view free")[0], {"mode": "free"})


if __name__ == "__main__":
    unittest.main()
