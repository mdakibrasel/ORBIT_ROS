"""A planner may send JSON null for an unused text field; that is an empty text, not the word "None" (fix log #135)."""
import os, sys, unittest
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT)
from orbit_ros.metatool.plan import Plan
from orbit_ros.metatool.validator import validate
from orbit_ros.nao.humanoid import HUMANOID_TOOLS


def codes(plan): return [i.code for i in validate(plan, HUMANOID_TOOLS, set())]


class NullFieldTest(unittest.TestCase):
    def plan(self, **over):
        return Plan.from_dict({"goal": "turn left", "goal_struct": {}, "feasible": True, "refusal_reason": None,
                               "done_when": None, "revision": None, "steps": [
                                   {"id": "s1", "tool": "turn", "args": {"direction": "left", "degrees": 40}, "why": None}], **over})

    def test_null_text_fields_are_empty(self):
        p = self.plan()
        self.assertEqual((p.refusal_reason, p.done_when, p.steps[0].why, p.revision), ("", "", "", 0))

    def test_null_refusal_reason_is_not_a_refusal(self):
        # live plan_repair5, 14 Dec 13:30 UTC: the repaired plan was dropped with "refusal_reason is set ('None')"
        self.assertNotIn("REFUSAL_MISMATCH", codes(self.plan()))

    def test_a_stated_reason_with_motion_steps_is_still_rejected(self):
        self.assertIn("REFUSAL_MISMATCH", codes(self.plan(refusal_reason="unsafe")))

    def test_a_refusal_with_null_reason_still_needs_a_reason(self):
        self.assertIn("EMPTY", codes(self.plan(feasible=False, steps=[])))


if __name__ == "__main__":
    unittest.main()
