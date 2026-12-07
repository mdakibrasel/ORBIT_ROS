"""Support polygon used by the whole-body balance guard (WebotsNao._support_feet), without Webots."""
import types, unittest

from orbit_ros.nao import motion_library as ml
from orbit_ros.nao.humanoid import WebotsNao

LEFT = ml.foot_corners((0.0, 0.05, 0.0), (1, 0, 0, 0, 1, 0, 0, 0, 1))
RIGHT = ml.foot_corners((0.0, -0.05, 0.0), (1, 0, 0, 0, 1, 0, 0, 0, 1))
MIN = 0.1 * ml.BODY_WEIGHT_N


def stub(feet):
    s = types.SimpleNamespace(FOOT_GROUNDED_M=WebotsNao.FOOT_GROUNDED_M, _foot_state=lambda: feet)
    return lambda: WebotsNao._support_feet(s, MIN)


class SupportFeetTest(unittest.TestCase):
    def test_unloaded_sole_on_the_floor_still_supports(self):
        # live TaiChi weight shift: all load on the right FSR, left sole still on the floor
        feet = stub([(-0.6, LEFT, 0.012), (50.0, RIGHT, 0.010)])()
        self.assertGreater(ml.support_margin((0.0, 0.0), feet, MIN), 0)

    def test_lifted_foot_does_not_support(self):
        feet = stub([(-0.6, LEFT, 0.040), (50.0, RIGHT, 0.010)])()
        self.assertLess(ml.support_margin((0.0, 0.0), feet, MIN), 0)

    def test_com_outside_both_grounded_feet_is_still_a_violation(self):
        feet = stub([(25.0, LEFT, 0.010), (25.0, RIGHT, 0.010)])()
        self.assertLess(ml.support_margin((0.15, 0.0), feet, MIN), 0)


if __name__ == "__main__":
    unittest.main()
