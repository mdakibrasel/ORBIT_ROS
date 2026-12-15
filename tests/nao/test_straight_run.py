"""Speed (9 Dec): the long stride looks ahead along collinear waypoints (HumanoidSession._straight_run)."""
import unittest

from orbit_ros.nao.humanoid import HumanoidSession

run = HumanoidSession._straight_run


class StraightRunTest(unittest.TestCase):
    def test_dense_collinear_waypoints_give_the_whole_straight_run(self):
        # the live route of 5 Dec: x = 5.05, a waypoint every 0.1 m from y 3.75 to 4.75
        wps = [(5.05, 3.75 + 0.1 * k) for k in range(11)]
        self.assertAlmostEqual(run((5.05, 3.65), wps, 0), 1.1, places=6)
        self.assertGreaterEqual(run((5.05, 3.65), wps, 0), HumanoidSession.LONG_STRIDE_MIN_M)

    def test_a_corner_ends_the_run(self):
        wps = [(1.0, 0.0), (2.0, 0.0), (2.0, 1.0), (2.0, 2.0)]
        self.assertAlmostEqual(run((0.0, 0.0), wps, 0), 2.0, places=6)

    def test_small_planner_jitter_stays_in_the_run(self):
        wps = [(0.5, 0.0), (1.0, 0.03), (1.5, 0.0), (2.0, 0.02)]
        self.assertAlmostEqual(run((0.0, 0.0), wps, 0), (2.0 ** 2 + 0.02 ** 2) ** 0.5, places=6)

    def test_a_precise_final_approach_is_not_extended_into(self):
        wps = [(0.5, 0.0), (1.0, 0.0), (1.5, 0.0)]
        self.assertAlmostEqual(run((0.0, 0.0), wps, 0, arrival_tolerance=0.12), 1.0, places=6)
        self.assertAlmostEqual(run((0.0, 0.0), wps, 0, arrival_tolerance=0.3), 1.5, places=6)

    def test_never_shorter_than_the_next_waypoint(self):
        wps = [(1.0, 0.0), (0.5, 0.5)]
        self.assertAlmostEqual(run((0.0, 0.0), wps, 0), 1.0, places=6)

    def test_lookahead_is_off_until_validated_live(self):
        self.assertFalse(HumanoidSession.LONG_STRIDE_LOOKAHEAD)


if __name__ == "__main__":
    unittest.main()
