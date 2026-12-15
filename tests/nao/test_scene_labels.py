"""Geometry labels for the household detector (orbit_ros/nao/scene_labels.py) and the AP used to evaluate it
(tools/vision/eval_detector.py). Pure geometry: no simulator."""
import math
import os
import sys
import unittest
from unittest import mock

from orbit_ros.nao import house, scene_labels as sl

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "tools", "vision"))
import eval_detector as ev  # noqa: E402


def R_of(yaw_deg, pitch_deg=0.0):
    """Row-major world orientation of a Webots camera (x forward, y left, z up) turned by yaw, pitched down by pitch."""
    y, p = math.radians(yaw_deg), math.radians(pitch_deg)
    cy, sy, cp, sp = math.cos(y), math.sin(y), math.cos(p), math.sin(p)
    return [cy * cp, -sy, cy * sp, sy * cp, cy, sy * sp, -sp, 0, cp]


class TestScene(unittest.TestCase):
    def test_three_interior_doorways(self):
        self.assertEqual(sl._doorways(), [(4.4, 4.5, 5.6, 4.5), (6, 1.4, 6, 2.6), (6, 5.9, 6, 7.1)])

    def test_every_class_is_known_and_portals_present(self):
        solids, portals = sl.scene_solids()
        self.assertEqual(sorted({p["cls"] for p in portals}), ["doorway", "window"])
        self.assertEqual(sum(p["cls"] == "window" for p in portals), len(house.WINDOWS))
        self.assertIn("door", {s["cls"] for s in solids})
        for s in solids:
            self.assertTrue(s["cls"] is None or s["cls"] in sl.CLASSES, s)

    def test_living_room_view_sees_the_tv_wall(self):
        x, y, yaw = house.ROOMS["living_room"][0]
        labels = sl.label_view((x, y, 0.51), R_of(yaw), 640, 480, 1.0)
        classes = {l["cls"] for l in labels}
        self.assertTrue({"tv", "tv stand", "door"} <= classes, classes)
        for l in labels:
            x0, y0, x1, y1 = l["bbox_xyxy"]
            self.assertTrue(0 <= x0 < x1 <= 640 and 0 <= y0 < y1 <= 480, l)


class TestOcclusion(unittest.TestCase):
    def _scene(self, front_occl):
        front = {"id": "a", "cls": "chair", "label": "chair", "lo": (2.0, -0.5, 0.0), "hi": (2.4, 0.5, 1.0),
                 "occl": ((2.0, -0.5, 0.0), (2.4, 0.5, 1.0)) if front_occl else None}
        back = {"id": "b", "cls": "wardrobe", "label": "wardrobe", "lo": (4.0, -2.0, 0.0), "hi": (4.5, 2.0, 1.0),
                "occl": ((4.0, -2.0, 0.0), (4.5, 2.0, 1.0))}
        return [front, back], []

    def _labels(self, front_occl):
        with mock.patch.object(sl, "scene_solids", lambda: self._scene(front_occl)):
            return {l["id"]: l for l in sl.label_view((0.0, 0.0, 0.5), R_of(0), 640, 480, 1.0)}

    def test_solid_front_object_hides_part_of_the_one_behind(self):
        L = self._labels(True)
        self.assertLess(L["b"]["visible_fraction"], 0.8)
        self.assertEqual(L["a"]["visible_fraction"], 1.0)

    def test_see_through_front_object_hides_nothing(self):
        L = self._labels(False)
        self.assertEqual(L["b"]["visible_fraction"], 1.0)

    def test_yolo_lines_are_normalised(self):
        lines = sl.to_yolo([{"cls": "chair", "bbox_xyxy": [0, 0, 320, 240]}], 640, 480, {"chair": 3})
        self.assertEqual(lines, ["3 0.250000 0.250000 0.500000 0.500000"])


class TestAP(unittest.TestCase):
    def test_perfect_and_empty(self):
        g = {"i1": [[0, 0, 10, 10]], "i2": [[5, 5, 20, 20]]}
        ap, p, r = ev.ap_at([("i1", 0.9, [0, 0, 10, 10]), ("i2", 0.8, [5, 5, 20, 20])], g, 0.5)
        self.assertAlmostEqual(ap, 1.0); self.assertEqual((p, r), (1.0, 1.0))
        ap, p, r = ev.ap_at([], g, 0.5)
        self.assertEqual((ap, r), (0.0, 0.0))

    def test_false_positive_ranked_first_lowers_ap(self):
        g = {"i1": [[0, 0, 10, 10]]}
        ap, p, r = ev.ap_at([("i1", 0.9, [50, 50, 60, 60]), ("i1", 0.8, [0, 0, 10, 10])], g, 0.5)
        self.assertAlmostEqual(ap, 0.5); self.assertAlmostEqual(p, 0.5); self.assertEqual(r, 1.0)

    def test_duplicate_detection_counts_once(self):
        g = {"i1": [[0, 0, 10, 10]]}
        ap, p, r = ev.ap_at([("i1", 0.9, [0, 0, 10, 10]), ("i1", 0.8, [0, 0, 10, 10])], g, 0.5)
        self.assertEqual(r, 1.0); self.assertAlmostEqual(p, 0.5)


if __name__ == "__main__":
    unittest.main()
