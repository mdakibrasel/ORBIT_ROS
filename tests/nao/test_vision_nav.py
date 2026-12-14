import math
import unittest

from orbit_ros.nao import vision_nav as vn

W, H, HFOV = 320, 240, math.radians(60.97)
WOOD = (150, 110, 70)          # r, g, b of a parquet-like floor
DEEP = math.radians(40)        # camera pitched down like the NAO's lower head camera


def camera(pitch=DEEP, height=0.48):
    """Camera at (0, 0, height) facing +x, pitched down: rotation about y applied to x-forward/y-left/z-up axes."""
    c, s = math.cos(pitch), math.sin(pitch)
    return (0.0, 0.0, height), [c, 0, s, 0, 1, 0, -s, 0, c]


def frame(paint=None):
    """BGRA frame of a uniform floor; paint(u, v) may return another (r, g, b) for a pixel."""
    out = bytearray(W * H * 4)
    for v in range(H):
        for u in range(W):
            r, g, b = (paint(u, v) if paint else None) or WOOD
            i = (v * W + u) * 4
            out[i:i + 4] = bytes((b, g, r, 255))
    return bytes(out)


def ground_uv(x, y, pos, R):
    """Pixel of a floor point (inverse of the module's projection) for building test images."""
    d = (x - pos[0], y - pos[1], -pos[2])
    cam = [R[0] * d[0] + R[3] * d[1] + R[6] * d[2], R[1] * d[0] + R[4] * d[1] + R[7] * d[2], R[2] * d[0] + R[5] * d[1] + R[8] * d[2]]
    f = (W / 2) / math.tan(HFOV / 2)
    return W / 2 - f * cam[1] / cam[0], H / 2 - f * cam[2] / cam[0]


def run(image, obstacles=(), walls=()):
    pos, R = camera()
    return vn.scan(image, W, H, HFOV, pos, R, (0.0, 0.0, 0.0), list(obstacles), list(walls), (100, 100),
                   lambda x, y: "parquet")


class TestProjection(unittest.TestCase):
    def test_centre_pixel_hits_the_floor_ahead_at_the_pitch_distance(self):
        pos, R = camera()
        x, y = vn.ground_point(pos, R, vn.pixel_ray(W / 2, H / 2, W, H, HFOV))
        self.assertAlmostEqual(x, 0.48 / math.tan(DEEP), places=6)
        self.assertAlmostEqual(y, 0.0, places=6)
        x, y = vn.ground_point(pos, R, vn.pixel_ray(0, H / 2, W, H, HFOV))        # image left edge looks to the left
        self.assertGreater(y, 0.0)

    def test_rays_above_the_horizon_never_hit_the_floor(self):
        pos, R = camera(pitch=0.0)
        self.assertIsNone(vn.ground_point(pos, R, vn.pixel_ray(W / 2, 0, W, H, HFOV)))


class TestScan(unittest.TestCase):
    def test_plain_floor_is_clear(self):
        r = run(frame())
        self.assertIsNone(r["obstacle"])
        self.assertEqual(r["clear_m"], vn.LOOK_AHEAD_M)
        self.assertGreater(r["floor_blocks"], 50)

    def test_shadow_on_the_floor_is_not_an_obstacle(self):
        pos, R = camera()
        u0, v0 = ground_uv(0.7, 0.0, pos, R)
        dark = tuple(int(c * 0.55) for c in WOOD)                             # same colour, darker: a shadow
        r = run(frame(lambda u, v: dark if abs(u - u0) < 60 and abs(v - v0) < 30 else None))
        self.assertIsNone(r["obstacle"])

    def test_unmapped_object_in_the_corridor_is_found_at_its_base(self):
        pos, R = camera()
        u0, v_base = ground_uv(0.6, 0.0, pos, R)
        _, v_top = ground_uv(0.9, 0.0, pos, R)
        r = run(frame(lambda u, v: (40, 80, 200) if abs(u - u0) < 30 and v_top <= v <= v_base else None))
        ob = r["obstacle"]
        self.assertIsNotNone(ob)
        self.assertAlmostEqual(ob["distance_m"], 0.6, delta=0.08)
        self.assertLess(abs(ob["lateral_m"]), 0.1)

    def test_object_beside_the_corridor_is_ignored(self):
        pos, R = camera()
        u0, v0 = ground_uv(0.6, 0.5, pos, R)                                  # 0.5 m to the left
        r = run(frame(lambda u, v: (40, 80, 200) if abs(u - u0) < 25 and abs(v - v0) < 25 else None))
        self.assertIsNone(r["obstacle"])
        self.assertGreater(r["outliers"], 0)

    def test_mapped_furniture_is_explained_by_the_map(self):
        pos, R = camera()
        u0, v_base = ground_uv(0.6, 0.0, pos, R)
        _, v_top = ground_uv(0.9, 0.0, pos, R)
        table = {"label": "table", "x": 0.75, "y": 0.0, "sx": 0.3, "sy": 0.4}
        r = run(frame(lambda u, v: (40, 80, 200) if abs(u - u0) < 30 and v_top <= v <= v_base else None), obstacles=[table])
        self.assertIsNone(r["obstacle"])

    def test_texture_tolerant_material_still_finds_a_coloured_object(self):
        # dark parquet uses a wider measured chroma tolerance (plank colours); a saturated object must still be found
        pos, R = camera()
        u0, v_base = ground_uv(0.6, 0.0, pos, R)
        _, v_top = ground_uv(0.9, 0.0, pos, R)
        image = frame(lambda u, v: (40, 80, 200) if abs(u - u0) < 30 and v_top <= v <= v_base else None)
        r = vn.scan(image, W, H, HFOV, pos, R, (0.0, 0.0, 0.0), [], [], (100, 100), lambda x, y: "parquet_dark")
        self.assertIsNotNone(r["obstacle"])
        self.assertAlmostEqual(r["obstacle"]["distance_m"], 0.6, delta=0.08)

    def test_small_faint_cluster_is_texture_not_an_obstacle(self):
        # three blocks just past the tolerance (a wood knot) are ignored; the same blocks in a vivid colour are not
        pos, R = camera()
        u0, v0 = ground_uv(0.6, 0.0, pos, R)
        knot = (172, 105, 66)                                  # slightly redder than WOOD
        faint = run(frame(lambda u, v: knot if abs(u - u0) < 24 and abs(v - v0) < 8 else None))
        vivid = run(frame(lambda u, v: (40, 80, 200) if abs(u - u0) < 24 and abs(v - v0) < 8 else None))
        self.assertIsNone(faint["obstacle"])
        self.assertIsNotNone(vivid["obstacle"])

    def test_floor_behind_a_wall_is_not_examined(self):
        self.assertTrue(vn.explained_by_map((0, 0), (1.0, 0.0), [], [(0.5, -1, 0.5, 1)], (10, 10)))
        self.assertFalse(vn.explained_by_map((0, 0), (0.4, 0.0), [], [(0.5, -1, 0.5, 1)], (10, 10)))


if __name__ == "__main__":
    unittest.main()


class TestSessionHook(unittest.TestCase):
    def _session(self):
        from orbit_ros.nao.humanoid import HumanoidSession
        s = HumanoidSession(sim="fake", log_dir=False)
        s.load_scene("living_room")
        s.vision_nav = True
        return s

    def _camera_at_robot(self, s):
        p = s._pose(); yaw = math.radians(p["yaw_deg"])
        cy, sy, c, si = math.cos(yaw), math.sin(yaw), math.cos(DEEP), math.sin(DEEP)
        # R = Rz(yaw) * Ry(pitch down)
        R = [cy * c, -sy, cy * si, sy * c, cy, sy * si, -si, 0, c]
        return (p["x"], p["y"], 0.48), R

    def test_camera_obstacle_stops_the_stride_and_joins_the_map(self):
        s = self._session()
        pos, R = self._camera_at_robot(s)
        p = s._pose(); yaw = math.radians(p["yaw_deg"])
        bx, by = p["x"] + 0.6 * math.cos(yaw), p["y"] + 0.6 * math.sin(yaw)
        tx, ty = p["x"] + 0.9 * math.cos(yaw), p["y"] + 0.9 * math.sin(yaw)
        u0, v_base = ground_uv(bx, by, pos, R)
        _, v_top = ground_uv(tx, ty, pos, R)
        image = frame(lambda u, v: (40, 80, 200) if abs(u - u0) < 30 and v_top <= v <= v_base else None)
        s.nao.floor_frame = lambda: (image, W, H, HFOV, pos, R)
        s.nao.floor_camera_off = lambda: None
        r = s._motion("forward")
        self.assertEqual(r["status"], "vetoed", r["message"])
        self.assertIn("camera", r["message"])
        self.assertTrue(any(o["label"] == "unknown obstacle (camera)" for o in s.known_obstacles()))
        self.assertEqual(s.last_vision["obstacle"]["blocks"] >= vn.MIN_BLOCKS, True)

    def test_clear_floor_lets_the_stride_go(self):
        s = self._session()
        pos, R = self._camera_at_robot(s)
        image = frame()
        s.nao.floor_frame = lambda: (image, W, H, HFOV, pos, R)
        s.nao.floor_camera_off = lambda: None
        self.assertEqual(s._motion("forward")["status"], "ok")
        self.assertIsNone(s.last_vision["obstacle"])


class TestProjectPoint(unittest.TestCase):
    def test_projection_inverts_the_floor_ray(self):
        pos, R = camera()
        for u, v in ((160, 200), (40, 230), (300, 150)):
            x, y = vn.ground_point(pos, R, vn.pixel_ray(u, v, W, H, HFOV))
            pu, pv = vn.project_point(pos, R, (x, y, 0.0), W, H, HFOV)
            self.assertAlmostEqual(pu, u, places=6)
            self.assertAlmostEqual(pv, v, places=6)

    def test_points_behind_the_camera_are_not_projected(self):
        pos, R = camera()
        self.assertIsNone(vn.project_point(pos, R, (-1.0, 0.0, 0.0), W, H, HFOV))


class TestRecoverTool(unittest.TestCase):
    def test_recovery_needs_the_flag_and_webots(self):
        from orbit_ros.nao.humanoid import HumanoidSession
        s = HumanoidSession(sim="fake", log_dir=False)
        s.load_scene("living_room")
        self.assertEqual(s.robot_call("recover_missing_boxes", {"table": 1})["status"], "rejected")
        self.assertEqual(s.robot_call("recover_missing_boxes", {"table": 5, "experimental": True})["status"], "rejected")
        r = s.robot_call("recover_missing_boxes", {"table": 1, "experimental": True})
        self.assertEqual(r["status"], "rejected")
        self.assertIn("Webots", r["message"])


class TestMaterialEdges(unittest.TestCase):
    def test_a_rug_edge_in_the_corridor_is_not_an_obstacle(self):
        pos, R = camera()
        rug = (180, 60, 60)
        def material(x, y): return "rug" if x >= 0.6 else "parquet"
        # the image shows parquet up to x = 0.6 m and a red rug beyond, with the boundary blurred over several pixels
        def paint(u, v):
            x, _ = vn.ground_point(pos, R, vn.pixel_ray(u, v, W, H, HFOV)) or (99, 0)
            return rug if x >= 0.6 else None
        r = vn.scan(frame(paint), W, H, HFOV, pos, R, (0.0, 0.0, 0.0), [], [], (100, 100), material)
        self.assertIsNone(r["obstacle"], r)


class TestOwnBrushIsNotAnObstacle(unittest.TestCase):
    """Live sweep 2026-12-04: the deployed cleaning brush in front of the feet was reported as an obstacle."""

    def _session(self, mode):
        from orbit_ros.nao.humanoid import HumanoidSession, FakeNao
        s = HumanoidSession(sim="fake", log_dir=False, memory=False, backend=FakeNao())
        s.load_scene("living_room")
        s.nao.brush_mode = mode
        return s

    def test_no_footprint_when_brush_is_off(self):
        s = self._session("off")
        self.assertEqual(s._brush_footprint({"x": 1.0, "y": 1.0, "yaw_deg": 0.0}), [])

    def test_footprint_covers_the_plate_ahead_of_the_robot(self):
        import math
        s = self._session("vacuum")
        for yaw in (0.0, 76.9, 180.0, -45.0):
            (box,) = s._brush_footprint({"x": 1.7, "y": 1.92, "yaw_deg": yaw})
            a = math.radians(yaw)
            for along in (0.15, 0.32, 0.49):                     # plate spans 0.32 +- 0.17 m ahead
                for side in (-0.125, 0.0, 0.125):
                    px = 1.7 + along * math.cos(a) - side * math.sin(a)
                    py = 1.92 + along * math.sin(a) + side * math.cos(a)
                    self.assertLessEqual(abs(px - box["x"]), box["sx"] / 2 + 1e-9)
                    self.assertLessEqual(abs(py - box["y"]), box["sy"] / 2 + 1e-9)
            self.assertGreater(abs(box["x"] - 1.7) + abs(box["y"] - 1.92), 0.25)   # ahead, not around the robot
