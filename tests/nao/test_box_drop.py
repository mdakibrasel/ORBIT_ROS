"""Dropped chocolate boxes (fix log #102): a box held over the floor is never let go at scene start, it is adopted and
carried home; boxes off their tables are detected after every transfer and reported by object_locations; a box on the
floor is reported as out of the hand's reach instead of being "recovered"."""
import unittest
from unittest import mock

from orbit_ros.nao import house
from orbit_ros.nao.humanoid import HumanoidSession

BLUE3 = next(i for i, it in enumerate(house.ITEMS) if it["label"] == "blue chocolate box"
             and abs(it["x"] - 3.63) < 0.01 and abs(it["y"] - 4.64) < 0.01)
BLUE3_NAME = f"blue_chocolate_box_{BLUE3}"


def fake_session():
    s = HumanoidSession(sim="fake", log_dir=False, memory=False)
    s.load_scene("living_room")
    return s


def record(name, colour, table, center, tipped=False):
    node = mock.Mock(name=name)
    node.getPosition.return_value = list(center)
    return {"name": name, "colour": colour, "initial_table": table, "node": node, "center": list(center), "tipped": tipped,
            "item": {"x": center[0], "y": center[1]}}


class TestOffTableDetection(unittest.TestCase):
    def test_off_table_boxes_lists_only_boxes_not_standing_on_a_table(self):
        s = fake_session()
        b = house.CHOCOLATE_BOXES[0]
        recs = [record("red_chocolate_box_1", "red", b["table"], (b["x"], b["y"], house.CHOCOLATE_BOX_CENTER_Z)),
                record(BLUE3_NAME, "blue", 3, (8.4915, 3.4942, 0.0125), tipped=True)]     # live 8 Dec, bedroom floor
        s._backend = mock.Mock()
        s.nao._box_center.side_effect = lambda node: node.getPosition()
        off = s._off_table_boxes(recs)
        self.assertEqual([o["name"] for o in off], [BLUE3_NAME])
        self.assertEqual(off[0]["where"], "on the floor, lying on its side")
        self.assertEqual(off[0]["object"], "blue box of table 3")
        self.assertEqual(off[0]["room"], "bedroom")

    def test_a_held_box_is_reported_as_held_not_dropped(self):
        s = fake_session()
        rec = record(BLUE3_NAME, "blue", 3, (8.38, 3.57, 0.459))
        s._backend = mock.Mock(); s.nao._box_center.side_effect = lambda node: node.getPosition()
        s._carry_state = {"record": rec, "colour": "blue", "from_table": 3}
        self.assertEqual(s._off_table_boxes([rec])[0]["where"], "held in the robot's hand")

    def test_transfer_reports_a_box_that_fell_during_it(self):
        s = fake_session(); s.sim = "webots"
        s._backend = mock.Mock(last_manipulation_contact=None)
        fell = {"name": "green_chocolate_box_9", "object": "green box of table 2", "where": "on the floor",
                "xyz": [9.5, 6.1, 0.0125]}
        s._off_table_boxes = mock.Mock(side_effect=[[], [fell]])
        s._transfer_chocolate_box = mock.Mock(return_value={"status": "ok", "message": "transferred the red chocolate box"})
        r = s._t_transfer_chocolate_box("red", 2, 1, True)
        self.assertEqual(r["status"], "failed")
        self.assertIn("green box of table 2 is now on the floor", r["message"])
        self.assertEqual(r["data"]["dropped_boxes"], [fell])

    def test_transfer_without_new_drops_is_unchanged(self):
        s = fake_session(); s.sim = "webots"
        s._backend = mock.Mock(last_manipulation_contact=None)
        old = {"name": BLUE3_NAME, "object": "blue box of table 3", "where": "on the floor", "xyz": [8.49, 3.49, 0.0125]}
        s._off_table_boxes = mock.Mock(side_effect=[[old], [old]])                # already on the floor before
        s._transfer_chocolate_box = mock.Mock(return_value={"status": "ok", "message": "transferred"})
        self.assertEqual(s._t_transfer_chocolate_box("red", 2, 1, True), {"status": "ok", "message": "transferred"})


class TestHeldBoxAtSceneStart(unittest.TestCase):
    KEPT = [{"box": "blue chocolate box", "name": BLUE3_NAME, "kept_in_hand": True, "before": [8.381, 3.573, 0.459],
             "would_land_on": "floor", "still_in_hand": True, "distance_to_hand_m": 0.02}]

    def _session(self, adopt):
        s = fake_session()
        real = s.nao
        nao = mock.Mock(wraps=real)
        nao.name = real.name
        nao.release_stray_box = mock.Mock(return_value=[dict(k) for k in self.KEPT])
        rec = record(BLUE3_NAME, "blue", 3, (8.38, 3.57, 0.459))
        nao.chocolate_box_records = mock.Mock(return_value=[rec])
        nao._named_root_nodes = mock.Mock(return_value={})
        nao.adopt_held_box = adopt
        nao.pose = mock.Mock(return_value=(8.124, 3.608, 16.1, False))
        nao.start = mock.Mock()
        s._backend = nao
        return s, rec

    def test_a_kept_box_is_adopted_and_carried_home_before_the_robot_is_moved(self):
        s, rec = self._session(mock.Mock(return_value={"monitor": lambda: None, "connector_locked": True}))
        seen = {}

        def ret(colour, experimental, home_table=None):
            seen["carry"] = dict(s._carry_state); seen["start_calls"] = s.nao.start.call_count
            s._carry_state = None                                  # placed on its table
            return {"status": "ok", "message": "returned the blue box of table 3 to its original position on table 3",
                    "data": {"placement_error_m": 0.002}}
        s._t_return_chocolate_box = mock.Mock(side_effect=ret)
        s._box_location = mock.Mock(return_value=(3, 3.63, 4.64, True))
        out = s.load_scene("living_room")
        s._t_return_chocolate_box.assert_called_once_with("blue", True, home_table=3)
        self.assertEqual(seen["start_calls"], 0)                   # not moved while holding it
        self.assertTrue(seen["carry"]["adopted"] and seen["carry"]["from_table"] == 3)
        s.nao.start.assert_called_once()                           # moved to the scene start only afterwards
        home = out["box_from_earlier_process_carried_home"]
        self.assertEqual((home["status"], home["measured_table"], home["still_held"]), ("ok", 3, False))
        self.assertNotIn("released_box_from_earlier_process", out)

    def test_a_box_that_cannot_be_locked_stays_in_the_hand_and_the_robot_stays_put(self):
        s, _ = self._session(mock.Mock(side_effect=ValueError("the box in the hand is outside the hand connector's reach")))
        s._t_return_chocolate_box = mock.Mock()
        out = s.load_scene("living_room")
        s.nao.start.assert_not_called()
        s._t_return_chocolate_box.assert_not_called()
        self.assertIn("still holds the blue chocolate box", out["warning"])
        self.assertTrue(out["box_from_earlier_process_still_held"]["still_in_hand_unlocked"])

    def test_a_failed_return_keeps_the_box_held_with_the_carry_state(self):
        s, _ = self._session(mock.Mock(return_value={"monitor": lambda: None}))
        s._t_return_chocolate_box = mock.Mock(return_value={"status": "failed", "message": "path blocked"})
        s._t_transfer_chocolate_box = mock.Mock(return_value={"status": "failed", "message": "path blocked"})
        out = s.load_scene("living_room")
        s.nao.start.assert_not_called()
        self.assertIsNotNone(s._carry_state)                       # retry possible; nothing was let go
        self.assertTrue(out["box_from_earlier_process_still_held"]["still_held"])
        s._t_transfer_chocolate_box.assert_called_once_with("blue", 3, 3, True, box_name=BLUE3_NAME)


class TestSonarFieldsAtTheIncidentPose(unittest.TestCase):
    """box_routes4 2 -> 4 stopped at (8.124, 3.608) heading 16.1 deg with the box in the hand: 'unknown obstacle (sonar)'.
    drop_diagnosis (live, arms down, no box): Sonar/Left 0.664 m, Sonar/Right 1.22 m. Table 4 (mapped) is 0.67 m to the
    left, about 50 deg off the heading: inside the left sonar's field (-4 .. +56 deg), outside the old +-45 deg check."""
    POSE = {"x": 8.124, "y": 3.608, "yaw_deg": 16.1}
    OPEN = {"x": 2.5, "y": 2.5, "yaw_deg": 180.0}       # living room: nothing mapped within 2 m in +-60 deg

    def _session(self, sides):
        s = fake_session()
        s._backend = mock.Mock()
        s.nao.sonar_sides.return_value = sides
        s.last_vision = None
        return s

    def test_the_measured_left_echo_is_explained_by_table_4(self):
        s = self._session({"left": 0.664, "right": 1.22})
        self.assertIsNone(s._sonar_check(dict(self.POSE)))
        self.assertEqual(s.sonar_obs, [])

    def test_the_old_cone_did_not_explain_it(self):
        s = self._session({"left": 0.664, "right": 1.22})
        cone = [s._ray(8.124, 3.608, 16.1 + a)[0] for a in range(-45, 46, 5)]
        self.assertFalse(any(e is not None and e <= 0.664 + 0.3 for e in cone))

    def test_an_unexplained_echo_straight_ahead_still_stops_the_step(self):
        s = self._session({"left": 0.5, "right": 0.5})                 # open floor ahead in the map, both sonars answer
        s2 = self._session(None); s2.nao.sonar.return_value = 0.5      # a backend with only the nearest echo
        for sess in (s, s2):
            p = dict(self.OPEN)
            self.assertIn("not on the map", sess._sonar_check(p))
            self.assertAlmostEqual(sess.sonar_obs[-1]["y"], 2.5, delta=0.01)   # remembered straight ahead

    def test_a_one_sided_echo_is_remembered_along_that_sonars_axis(self):
        s = self._session({"left": 0.5, "right": None})
        self.assertIn("not on the map", s._sonar_check(dict(self.OPEN)))
        ob = s.sonar_obs[-1]
        self.assertLess(ob["y"], 2.3)                                   # facing -x, the left is -y: not straight ahead

    def test_fake_sonar_has_the_nao_fields(self):
        s = fake_session()
        s.nao.x, s.nao.y, s.nao.yaw = 8.124, 3.608, 16.1
        sides = s.nao.sonar_sides()
        self.assertIsNotNone(sides["left"]); self.assertLess(sides["left"], 0.8)   # table 4, as live
        self.assertEqual(s.nao.sonar(), min(v for v in sides.values() if v is not None))


class TestFloorBoxIsNotFakedAsRecovered(unittest.TestCase):
    def test_lowest_pinch_reach_is_far_above_a_box_on_the_floor(self):
        import numpy as np
        from orbit_ros.nao.reach_kinematics import pinch_angles, pinch_box_point
        lowest = min(pinch_box_point(pinch_angles(p, r, e))[2]
                     for p in np.linspace(-2.08, 2.08, 27) for r in np.linspace(-1.32, 0.31, 9) for e in np.linspace(0.035, 1.54, 9))
        standing_origin = 0.306
        self.assertGreater(standing_origin + lowest, 0.10)         # the hand stops >= 10 cm above the floor box (0.0125 m)
        self.assertAlmostEqual(HumanoidSession.LOWEST_PINCH_BOX_Z_M, standing_origin + lowest, delta=0.02)


if __name__ == "__main__":
    unittest.main()
