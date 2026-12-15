"""Offline checks of the household-vision tools (tools/vision/): target choice of the live category check, and that a
detection is scored against the geometry label of the measured camera pose. No simulator, no detector."""
import importlib.util
import os
import unittest
from unittest import mock

from orbit_ros.nao import house, scene_labels
from tests.nao.test_scene_labels import R_of

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


def load(name):
    spec = importlib.util.spec_from_file_location(name, os.path.join(ROOT, "tools", "vision", name + ".py"))
    m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m); return m


class TestLiveCategoryTargets(unittest.TestCase):
    def test_one_target_per_category_including_openings(self):
        lc = load("live_category_check")
        t = lc.targets([])
        classes = [c for c, _ in t]
        self.assertEqual(len(classes), len(set(classes)))
        self.assertTrue({"window", "doorway", "door", "chocolate box", "box table", "tv"} <= set(classes))
        for c, it in t:
            self.assertIsNotNone(it.get("room") or house.room_of(it["x"], it["y"]), it)

    def test_detection_overlapping_the_label_counts_and_elsewhere_does_not(self):
        lc = load("live_category_check")
        x, y, yaw = house.ROOMS["living_room"][0]
        pos, R = (x, y, 0.51), R_of(yaw)
        tv = next(l for l in scene_labels.label_view(pos, R, 640, 480, 1.0) if l["cls"] == "tv")
        item = next(it for c, it in lc.targets(["television"]) if c == "tv")

        def run(bbox):
            replies = {
                "load_scene": {"status": "ok"}, "go_to_room": {"status": "ok"}, "turn_to_object": {"status": "ok"},
                "detect_objects": {"status": "ok", "data": {
                    "image_width": 640, "image_height": 480, "model": "test",
                    "camera_pose": {"position_m": list(pos), "orientation": R, "hfov_rad": 1.0},
                    "detections": [{"label": "tv", "confidence": 0.9, "bbox_xyxy": bbox}], "scene": {"objects": []}}}}
            srv = mock.Mock(); srv.call_tool.side_effect = lambda name, args: (replies[name], False)
            with mock.patch.object(lc, "HumanoidSession"), mock.patch.object(lc, "HumanoidMcpServer", return_value=srv), \
                 mock.patch.object(lc, "targets", return_value=[("tv", item)]), \
                 mock.patch.object(lc, "OUT", os.path.join(ROOT, "results_mcp", "_test_vision_live")), \
                 mock.patch("sys.argv", ["x"]), mock.patch("builtins.print"):
                lc.main()
            import json
            return json.load(open(os.path.join(ROOT, "results_mcp", "_test_vision_live", "summary.json")))

        self.assertEqual(run(tv["bbox_xyxy"])["detected"], 1)
        self.assertEqual(run([0, 0, 20, 20])["detected"], 0)


if __name__ == "__main__":
    unittest.main()
