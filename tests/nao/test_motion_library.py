import unittest

from orbit_ros.nao import motion_library as ml
from orbit_ros.nao.humanoid import HumanoidSession

# Joint limits of the NAO H25 (Aldebaran documentation; the same ranges as Cyberbotics' Nao.proto). The Webots player
# re-reads the real limits from the motors before moving; this offline check keeps the library itself inside them.
LIMITS = {
    "HeadYaw": (-2.0857, 2.0857), "HeadPitch": (-0.672, 0.5149),
    "LShoulderPitch": (-2.0857, 2.0857), "RShoulderPitch": (-2.0857, 2.0857),
    "LShoulderRoll": (-0.3142, 1.3265), "RShoulderRoll": (-1.3265, 0.3142),
    "LElbowYaw": (-2.0857, 2.0857), "RElbowYaw": (-2.0857, 2.0857),
    "LElbowRoll": (-1.5446, -0.0349), "RElbowRoll": (0.0349, 1.5446),
    "LWristYaw": (-1.8238, 1.8238), "RWristYaw": (-1.8238, 1.8238),
    "LHipYawPitch": (-1.1453, 0.7408), "RHipYawPitch": (-1.1453, 0.7408),
    "LHipRoll": (-0.3794, 0.7904), "RHipRoll": (-0.7904, 0.3794),
    "LHipPitch": (-1.5358, 0.4840), "RHipPitch": (-1.5358, 0.4840),
    "LKneePitch": (-0.0923, 2.1125), "RKneePitch": (-0.0923, 2.1125),
    "LAnklePitch": (-1.1895, 0.9228), "RAnklePitch": (-1.1895, 0.9228),
    "LAnkleRoll": (-0.3976, 0.7690), "RAnkleRoll": (-0.7690, 0.3976),
}


def session(open_floor=False):
    s = HumanoidSession(sim="fake", log_dir=False)
    s.load_scene("living_room")
    if open_floor:   # the scene starts on the charging dock, 0.45 m from its backdrop: walk to open floor for routines
        r = s.robot_call("go_to", {"x": 4.6, "y": 3.1})
        assert r["status"] == "ok", r["message"]
    return s


class TestLibrary(unittest.TestCase):
    def test_every_keyframe_respects_the_nao_joint_limits(self):
        for name, routine in ml.ROUTINES.items():
            for _, pose in routine.frames:
                for joint, value in pose.items():
                    lo, hi = LIMITS[joint]
                    self.assertTrue(lo <= value <= hi, f"{name}: {joint}={value} outside [{lo}, {hi}]")

    def test_postures_chain_from_standing_back_to_standing(self):
        r = ml.ROUTINES
        self.assertEqual((r["sit_down"].start, r["sit_down"].end), ("standing", "sitting"))
        self.assertEqual((r["lie_down"].start, r["lie_down"].end), ("sitting", "lying_back"))
        self.assertEqual((r["sit_up"].start, r["sit_up"].end), ("lying_back", "sitting"))
        self.assertEqual((r["stand_from_sit"].start, r["stand_from_sit"].end), ("sitting", "standing"))
        for name in ("dance", "tai_chi"):
            self.assertEqual((r[name].start, r[name].end), ("standing", "standing"))
            self.assertTrue(r[name].balance and r[name].restore_start)

    def test_upright_leg_helper_keeps_the_torso_vertical_and_feet_flat(self):
        pose = ml.legs(1.3, sway=0.1)
        for side in "LR":
            self.assertAlmostEqual(pose[f"{side}HipPitch"] + pose[f"{side}KneePitch"] + pose[f"{side}AnklePitch"], 0.0)
            self.assertAlmostEqual(pose[f"{side}HipRoll"] + pose[f"{side}AnkleRoll"], 0.0)

    def test_support_margin_inside_outside_and_single_foot(self):
        flat = [1, 0, 0, 0, 1, 0, 0, 0, 1]
        feet = [(25.0, ml.foot_corners((0, 0.05, 0), flat)), (25.0, ml.foot_corners((0, -0.05, 0), flat))]
        self.assertAlmostEqual(ml.support_margin((0, 0), feet), 0.0735)
        self.assertLess(ml.support_margin((0.12, 0), feet), 0)
        lifted = [(25.0, feet[0][1]), (1.0, feet[1][1])]                 # right foot unloaded: only the left sole supports
        self.assertLess(ml.support_margin((0, -0.05), lifted), 0)
        self.assertIsNone(ml.support_margin((0, 0), [(1.0, feet[0][1])]))

    def test_spline_passes_through_keyframes_and_starts_and_ends_at_rest(self):
        times, values = [0, 1, 2, 3], [0.0, 1.0, 0.5, 0.0]
        for t, v in zip(times, values):
            self.assertAlmostEqual(ml.catmull_rom(times, values, t), v)
        eps = 1e-4
        self.assertAlmostEqual((ml.catmull_rom(times, values, eps) - values[0]) / eps, 0.0, places=2)


class TestSessionPostures(unittest.TestCase):
    def test_sitting_blocks_walking_until_stand_up(self):
        s = session(open_floor=True)
        self.assertEqual(s.robot_call("sit_down", {})["status"], "ok")
        self.assertEqual(s.posture, "sitting")
        r = s.robot_call("walk_forward", {"steps": 1})
        self.assertEqual(r["status"], "rejected")
        self.assertIn("sitting", r["message"])
        self.assertEqual(s.robot_call("stand_up", {})["status"], "ok")
        self.assertEqual(s.posture, "standing")
        self.assertEqual(s.robot_call("walk_forward", {"steps": 1})["status"], "ok")

    def test_lie_down_from_standing_sits_first(self):
        s = session(open_floor=True)
        r = s.robot_call("lie_down", {"experimental": True})
        self.assertEqual(r["status"], "ok", r["message"])
        self.assertEqual(s.posture, "lying_back")
        self.assertEqual(s.nao.played[-2:], ["sit_down", "lie_down"])
        self.assertEqual(s.robot_call("dance", {})["status"], "rejected")

    def test_lie_down_needs_the_experimental_flag(self):
        self.assertEqual(session().robot_call("lie_down", {})["status"], "rejected")

    def test_dance_and_tai_chi_end_standing(self):
        s = session(open_floor=True)
        for tool in ("dance", "tai_chi"):
            r = s.robot_call(tool, {})
            self.assertEqual(r["status"], "ok", r["message"])
            self.assertEqual(s.posture, "standing")

    def test_a_fall_during_a_routine_is_recorded_and_needs_stand_up(self):
        s = session(open_floor=True)
        s.nao.fall_on.add("dance")
        self.assertEqual(s.robot_call("dance", {})["status"], "failed")
        self.assertTrue(s._pose()["fallen"])
        self.assertEqual(s.robot_call("walk_forward", {"steps": 1})["status"], "rejected")
        self.assertEqual(s.robot_call("stand_up", {})["status"], "ok")


if __name__ == "__main__":
    unittest.main()


class TestTableRoutes(unittest.TestCase):
    def test_route_visits_every_table_in_order_with_repeats(self):
        s = session()
        route = [1, 3, 1, 4, 1, 2, 1]
        r = s.robot_call("visit_tables", {"route": route})
        self.assertEqual(r["status"], "ok", r["message"])
        self.assertEqual(r["data"]["completed"], len(route))
        self.assertEqual([leg["leg"] for leg in r["data"]["legs"]],
                         ["start->1", "1->3", "3->1", "1->4", "4->1", "1->2", "2->1"])
        self.assertTrue(s._at_table_front(1))
        # consecutive commands continue from the real pose; a repeated table is a no-op leg
        r = s.robot_call("visit_tables", {"route": [1, 4]})
        self.assertEqual(r["status"], "ok", r["message"])
        self.assertEqual(r["data"]["legs"][0]["note"], "already at this table")
        self.assertTrue(s._at_table_front(4))

    def test_route_arguments_are_validated(self):
        s = session()
        for bad in ([], [0], [5], [1, "2"], [True], list(range(1, 5)) * 6, "1,3"):
            r = s.robot_call("visit_tables", {"route": bad})
            self.assertEqual(r["status"], "rejected", bad)
