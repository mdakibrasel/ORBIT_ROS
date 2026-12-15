"""Scene graph of camera detections (orbit_ros/nao/scene_graph.py): 3D only from geometry, rooms, relationships, tracks
and duplicate suppression. Pure geometry with the real house map: no simulator, no detector."""
import math
import unittest
from unittest import mock

from orbit_ros.nao import house, scene_graph as sg, scene_labels as sl
from tests.nao.test_scene_labels import R_of


def living_view():
    x, y, yaw = house.ROOMS["living_room"][0]
    return (x, y, 0.51), R_of(yaw), 640, 480, 1.0


class TestRays(unittest.TestCase):
    def test_centre_pixel_ray_is_the_optical_axis(self):
        d = sg.pixel_ray(320, 240, 640, 480, 1.0, R_of(30))
        self.assertAlmostEqual(d[0], math.cos(math.radians(30)), 6)
        self.assertAlmostEqual(d[1], math.sin(math.radians(30)), 6)
        self.assertAlmostEqual(d[2], 0.0, 6)

    def test_ray_matches_the_labeller_camera_model(self):
        d, U, V = sl._rays(640, 480, 1.0, (0, 0, 0.5), R_of(20, 10), 4)
        for i, j in ((0, 0), (37, 101), (119, 159)):
            mine = sg.pixel_ray(float(U[i, j]), float(V[i, j]), 640, 480, 1.0, R_of(20, 10))
            for a, b in zip(mine, d[i, j]): self.assertAlmostEqual(a, float(b), 9)

    def test_ray_down_hits_the_floor_at_the_measured_point(self):
        with mock.patch.object(sl, "scene_solids", lambda: ([], [])):
            p, what = sg.ray_cast((1.0, 2.0, 0.5), [math.cos(math.radians(45)), 0.0, -math.sin(math.radians(45))])
        self.assertEqual(what, "floor")
        self.assertAlmostEqual(p[0], 1.5, 3); self.assertAlmostEqual(p[1], 2.0, 3); self.assertAlmostEqual(p[2], 0.0, 3)

    def test_ray_into_empty_space_has_no_position(self):
        with mock.patch.object(sl, "scene_solids", lambda: ([], [])):
            self.assertEqual(sg.ray_cast((0, 0, 0.5), [0, 0, 1.0]), (None, None))


class TestSceneGraph(unittest.TestCase):
    def setUp(self):
        self.view = living_view()
        self.expected = sl.label_view(*self.view)
        self.tv = next(e for e in self.expected if e["cls"] == "tv")

    def test_detection_on_a_mapped_object_takes_its_mapped_position_and_room(self):
        g = sg.SceneGraph()
        f = g.update([{"label": "tv", "confidence": 0.81, "bbox_xyxy": self.tv["bbox_xyxy"]}], *self.view, timestamp=1.0,
                     expected=self.expected)
        o = f["objects"][0]
        self.assertEqual(o["position_source"], "map_association")
        self.assertEqual(o["map_id"], self.tv["id"])
        self.assertEqual(o["position_m"], self.tv["centre_world"])
        self.assertEqual(o["room"], house.room_of(*self.tv["centre_world"][:2]))
        self.assertTrue(o["observed"]); self.assertFalse(o["reached"])
        self.assertEqual(o["timestamp"], 1.0); self.assertEqual(o["confidence"], 0.81)

    def test_incompatible_class_is_not_associated(self):
        g = sg.SceneGraph()
        o = g.update([{"label": "toilet", "confidence": 0.5, "bbox_xyxy": self.tv["bbox_xyxy"]}], *self.view, timestamp=1.0,
                     expected=self.expected)["objects"][0]
        self.assertNotEqual(o["position_source"], "map_association")
        self.assertIsNone(o["map_id"])

    def test_unmatched_detection_is_placed_by_ray_cast_on_house_geometry(self):
        g = sg.SceneGraph()
        o = g.update([{"label": "cup", "confidence": 0.4, "bbox_xyxy": [300, 300, 340, 400]}], *self.view, timestamp=2.0,
                     expected=self.expected)["objects"][0]
        self.assertEqual(o["position_source"], "ray_cast")
        self.assertIsNotNone(o["ray_hit"])
        self.assertEqual(o["room"], house.room_of(*o["position_m"][:2]))

    def test_same_object_keeps_its_track_over_frames(self):
        g = sg.SceneGraph()
        det = [{"label": "tv", "confidence": 0.8, "bbox_xyxy": self.tv["bbox_xyxy"]}]
        a = g.update(det, *self.view, timestamp=1.0, expected=self.expected)["objects"][0]["track_id"]
        b = g.update(det, *self.view, timestamp=2.0, expected=self.expected)["objects"][0]["track_id"]
        self.assertEqual(a, b)
        self.assertEqual(len(g.tracks), 1)
        self.assertEqual(g.tracks[a]["timestamp"], 2.0)

    def test_duplicate_boxes_in_one_frame_become_one_object(self):
        g = sg.SceneGraph(); x0, y0, x1, y1 = self.tv["bbox_xyxy"]
        f = g.update([{"label": "tv", "confidence": 0.6, "bbox_xyxy": [x0 + 1, y0 + 1, x1 - 1, y1 - 1]},
                      {"label": "tv", "confidence": 0.9, "bbox_xyxy": self.tv["bbox_xyxy"]}], *self.view, timestamp=1.0,
                     expected=self.expected)
        self.assertEqual(len(f["objects"]), 1)
        self.assertEqual(f["objects"][0]["confidence"], 0.9)

    def test_ray_cast_tracks_match_by_distance(self):
        g = sg.SceneGraph()
        g.update([{"label": "cup", "confidence": 0.4, "bbox_xyxy": [300, 300, 340, 400]}], *self.view, timestamp=1.0,
                 expected=self.expected)
        g.update([{"label": "cup", "confidence": 0.5, "bbox_xyxy": [302, 300, 342, 400]}], *self.view, timestamp=2.0,
                 expected=self.expected)
        self.assertEqual(len(g.tracks), 1)


class TestRelationships(unittest.TestCase):
    def _o(self, tid, pos, lo, hi, u):
        return {"track_id": tid, "position_m": pos, "footprint": {"lo": lo, "hi": hi}, "bbox_xyxy": [u, 0, u + 10, 10]}

    def test_box_on_table_near_and_left_of(self):
        table = self._o("obj1", [1.0, 1.0, 0.35], [0.8, 0.9, 0.0], [1.2, 1.1, 0.35], 100)
        box = self._o("obj2", [1.0, 1.0, 0.375], [0.95, 0.97, 0.35], [1.05, 1.03, 0.40], 50)
        lamp = self._o("obj3", [1.5, 1.0, 0.8], [1.4, 0.9, 0.0], [1.6, 1.1, 1.6], 300)
        rel = sg._relationships([table, box, lamp])
        self.assertIn({"subject": "obj2", "relation": "on", "object": "obj1"}, rel)
        self.assertNotIn({"subject": "obj1", "relation": "on", "object": "obj2"}, rel)
        self.assertTrue(any(r["relation"] == "near" and {r["subject"], r["object"]} == {"obj1", "obj3"} for r in rel))
        lefts = [(r["subject"], r["object"]) for r in rel if r["relation"] == "left_of"]
        self.assertEqual(lefts, [("obj2", "obj1"), ("obj1", "obj3")])


if __name__ == "__main__":
    unittest.main()
