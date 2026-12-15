"""Offline geometry checks for tools/live/house_renders_live.py (no Webots): the tiles cover the house with overlap, the
view is near-orthographic, and the label ids cleared include every id the project writes."""
import math, os, sys, unittest
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT); sys.path.insert(0, os.path.join(ROOT, "tools", "live"))
import house_renders_live as R
from house_views_live import rot_matrix
from orbit_ros.nao import house


class TileGridTest(unittest.TestCase):
    def test_tiles_cover_the_house_with_overlap(self):
        for aspect in (1314 / 627, 16 / 9, 4 / 3):
            centres, (w, h) = R.tile_grid(aspect)
            x0, y0, x1, y1 = R.HOUSE
            # sample the house on a 5 cm grid: every point lies inside at least one tile
            for i in range(int((x1 - x0) / 0.05) + 1):
                for j in range(int((y1 - y0) / 0.05) + 1):
                    px, py = x0 + 0.05 * i, y0 + 0.05 * j
                    self.assertTrue(any(abs(px - cx) <= w / 2 + 1e-9 and abs(py - cy) <= h / 2 + 1e-9 for cx, cy in centres),
                                    (aspect, px, py))
            xs = sorted({round(c[0], 6) for c in centres}); ys = sorted({round(c[1], 6) for c in centres})
            if len(xs) > 1: self.assertLess(xs[1] - xs[0], w)       # neighbours overlap, no seam
            if len(ys) > 1: self.assertLess(ys[1] - ys[0], h)

    def test_rooms_inside_the_plan(self):
        x0, y0, x1, y1 = R.HOUSE
        for _s, (rx0, ry0, rx1, ry1), _f in house.ROOMS.values():
            self.assertTrue(x0 < rx0 - 0.12 and rx1 + 0.12 < x1 and y0 < ry0 - 0.12 and ry1 + 0.12 < y1)

    def test_view_is_near_orthographic(self):
        # parallax of a 2.4 m wall top at the tile edge, seen from TILE_Z: well under one 5 cm floor tile
        shift = 2.4 * (R.TILE_W_M / 2) / (R.TILE_Z - 2.4)
        self.assertLess(shift, 0.05)

    def test_tiles_separate_the_station_deck_from_the_floor(self):
        """Fix log #140: the 14 Dec plan lost the rug and the 4 mm deck with the world's near plane of 0.05 m."""
        from unittest import mock
        self.assertGreater(R.depth_step_m(R.TILE_Z, 0.05), 0.004)         # the fault reproduced
        self.assertLess(R.depth_step_m(R.TILE_Z, R.TILE_NEAR), 0.0004)
        self.assertLess(R.TILE_NEAR, R.TILE_Z - 10)                       # nothing in the house is clipped

        near = mock.Mock(value=0.05)
        near.getSFFloat.side_effect = lambda: near.value
        near.setSFFloat.side_effect = lambda v: setattr(near, "value", v)
        s = mock.Mock()
        s.nao.sup.getFromDef.return_value.getField.return_value = near
        seen = []
        with mock.patch.object(R, "shoot", lambda *_a: seen.append(near.value)):
            R.shoot_tiles(s, "out", {})
        self.assertEqual((seen, near.value), ([R.TILE_NEAR], 0.05))
        with mock.patch.object(R, "shoot", side_effect=RuntimeError), self.assertRaises(RuntimeError):
            R.shoot_tiles(s, "out", {})
        self.assertEqual(near.value, 0.05)                                # restored after a failure too

    def test_top_down_axes(self):
        Rm = rot_matrix(90, 90)
        fwd = [Rm[i][0] for i in range(3)]; up = [Rm[i][2] for i in range(3)]; left = [Rm[i][1] for i in range(3)]
        for got, want in ((fwd, (0, 0, -1)), (up, (0, 1, 0)), (left, (-1, 0, 0))):   # looks down, +y up, +x right
            self.assertTrue(all(abs(g - w) < 1e-9 for g, w in zip(got, want)), (got, want))

    def test_clears_every_project_label(self):
        from orbit_ros.nao.humanoid import HumanoidSession  # noqa: F401  (import check only)
        ids = set(R.LABEL_IDS)
        self.assertTrue(set(range(6)) <= ids and set(range(20, 26)) <= ids)
        self.assertTrue({40, 41, 50, 51} <= ids)            # task overlay text and its shadow

    def test_labels_stay_blank_while_stepping(self):
        """10 Dec renders: the backend's step() wrote the camera labels again after they had been blanked."""
        from orbit_ros.nao import humanoid
        backend = next(c for c in vars(humanoid).values() if isinstance(c, type) and "_overlay_labels" in vars(c))

        class Sup:
            def __init__(self): self.labels = {}
            def step(self, _dt): return 0
            def setLabel(self, index, text, *_args): self.labels[index] = text

        class Node:
            def getOrientation(self): return [1, 0, 0, 0, 1, 0, 0, 0, 1]

        class Cam:
            def getFov(self): return 1.0
            def getSamplingPeriod(self): return 200

        def run(stop):
            nao = object.__new__(backend)
            nao.sup, nao.dt, nao.node, nao.brush, nao.brush_mode = Sup(), 20, Node(), None, "off"
            nao._overlay_cams = {"CameraTop": (Cam(), Node()), "CameraBottom": (Cam(), Node())}
            if stop: R.stop_overlay_labels(nao)
            R.clear_labels(nao.sup)
            nao.step(40)
            return {k for k, text in nao.sup.labels.items() if text}

        self.assertEqual(run(stop=False), {40, 41, 50, 51})      # the fault reproduced
        self.assertEqual(run(stop=True), set())


class RenderCycleTest(unittest.TestCase):
    """tools/live/house_renders_cycle.py with Webots and the render script replaced by stand-ins."""
    TEXT = (b"Webots Project File version R2027a\r\northographicViewHeight: 1\r\n"
            b"renderingDevicePerspectives: station:display;0;0.6;0.2;0.03\r\n"
            b"renderingDevicePerspectives: orbit_nao:CameraTop;1;0.28;0.86;0.22\r\n"
            b"renderingDevicePerspectives: television_6:display;1;0.35;0.857;0.52\r\n")

    def cycle(self, render):
        import tempfile
        from unittest import mock
        import house_renders_cycle as C
        import orbit_webots
        calls = []
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "p.wbproj")
            with open(path, "wb") as f: f.write(self.TEXT)

            def read():
                with open(path, "rb") as f: return f.read()

            def fake_run(*_a, **_k):
                calls.append(("render", read())); return render()
            with mock.patch.object(C, "PROJECT_FILE", path), mock.patch.object(C, "BACKUPS", d), \
                    mock.patch.object(orbit_webots, "stop", lambda: calls.append(("stop", None))), \
                    mock.patch.object(orbit_webots, "start", lambda **_k: calls.append(("start", read()))), \
                    mock.patch.object(C.subprocess, "run", fake_run), mock.patch.object(C.time, "sleep", lambda _s: None):
                try: code = C.main(["--run"])
                except RuntimeError: code = "raised"
            return code, calls, read()

    def test_hidden_during_the_renders_and_restored_afterwards(self):
        import types
        code, calls, final = self.cycle(lambda: types.SimpleNamespace(returncode=0))
        self.assertEqual((code, [c[0] for c in calls]), (0, ["stop", "start", "render", "stop", "start"]))
        self.assertNotIn(b";1;0.", calls[2][1]); self.assertIn(b"CameraTop;0;0.28;0.86;0.22\r\n", calls[2][1])
        self.assertEqual((calls[-1][1], final), (self.TEXT, self.TEXT))

    def test_restored_when_the_renders_fail(self):
        def fail(): raise RuntimeError("render failed")
        code, calls, final = self.cycle(fail)
        self.assertEqual((code, calls[-1][0], final), ("raised", "start", self.TEXT))


if __name__ == "__main__":
    unittest.main()
