"""A repaired plan may depend on steps that already finished (fix log #120). Live 9 Dec (plan_repair_20261209T095403Z):
after the red box was moved away, the repair kept "after: [s1]" (s1 = go_to_table, done) and was refused as
"depends on unknown step 's1'", so the plan failed although the repair itself was valid."""
import unittest

from orbit_ros.metatool.plan import Plan
from orbit_ros.metatool.validator import validate
from orbit_ros.nao.humanoid import HUMANOID_TOOLS
from tests.metatool.test_execution_memory import ScriptedPlanner, agent_for, session


def dep_issues(plan, done_ids=()):
    return [i for i in validate(plan, HUMANOID_TOOLS, set(), done_ids=done_ids) if i.code == "BAD_DEP"]


class ValidatorDoneStepsTest(unittest.TestCase):
    REPAIR = {"goal": "go to the kitchen", "steps": [
        {"id": "s3", "tool": "go_to_room", "args": {"room": "kitchen"}, "after": ["s1"], "on_fail": "repair"}]}

    def test_dependency_on_a_done_step_is_valid(self):
        self.assertEqual(dep_issues(self.REPAIR, done_ids=["s1"]), [])

    def test_dependency_on_a_step_that_never_ran_is_still_refused(self):
        self.assertTrue(dep_issues(self.REPAIR, done_ids=[]))
        self.assertTrue(dep_issues(self.REPAIR, done_ids=["s2"]))


class SpliceTest(unittest.TestCase):
    PLAN = {"goal": "go to the kitchen", "goal_struct": {"verb": "go", "targets": {"object": "robot", "to": "kitchen"}},
            "steps": [{"id": "s1", "tool": "go_to_room", "args": {"room": "living_room"}, "on_fail": "repair"},
                      {"id": "s2", "tool": "go_to_object", "args": {"name": "no such thing"}, "after": ["s1"],
                       "on_fail": "repair"}]}

    def run_with(self, repair):
        s = session()
        agent = agent_for(s, ScriptedPlanner(repair), "")
        agent._plan = lambda instruction: Plan.from_dict(self.PLAN)
        return s, agent.run("go to the kitchen")

    def test_repair_waiting_for_the_done_step_runs(self):
        repair = {"goal": "go to the kitchen", "goal_struct": {"verb": "go", "targets": {"object": "robot", "to": "kitchen"}},
                  "steps": [{"id": "s3", "tool": "go_to_room", "args": {"room": "kitchen"}, "after": ["s1"]}]}
        s, rr = self.run_with(repair)
        self.assertTrue(rr.success, rr.steps)
        self.assertEqual(s._pose()["room"], "kitchen")

    def test_repair_reusing_an_old_id_keeps_its_own_dependencies(self):
        # the repair names its steps s1, s2 again: renamed on splice, and s2's dependency follows the rename
        repair = {"goal": "go to the kitchen", "goal_struct": {"verb": "go", "targets": {"object": "robot", "to": "kitchen"}},
                  "steps": [{"id": "s1", "tool": "go_to_room", "args": {"room": "bedroom"}},
                            {"id": "s2", "tool": "go_to_room", "args": {"room": "kitchen"}, "after": ["s1"]}]}
        s, rr = self.run_with(repair)
        self.assertTrue(rr.success, rr.steps)
        self.assertEqual(s._pose()["room"], "kitchen")
