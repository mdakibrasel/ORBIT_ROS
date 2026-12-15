"""Drift guard of a repaired plan (fix log #112): a repair may update the source of a task after the world changed, but
not the verb, the object or the destination. Live 9 Dec (plan_repair_20261209T055321Z) a correct repair was rejected
because the model named the same roles "from_table"/"to_table" instead of "from"/"to"."""
import unittest

from orbit_ros.metatool.plan import Plan
from orbit_ros.metatool.voting import same_goal
from tests.metatool.test_execution_memory import ScriptedPlanner, agent_for, session

LIVE_ORIGINAL = {"verb": "move", "targets": {"object": "red chocolate box", "from": "table 1", "to": "table 3"},
                 "constraints": None, "negations": None}


class SameGoalTest(unittest.TestCase):
    def test_renamed_roles_with_a_new_source_are_the_same_goal(self):
        # the live repair: same box and destination, source updated to where the box now stands
        repair = {"verb": "move", "targets": {"object": "red chocolate box", "from_table": "table 2", "to_table": "table 3"}}
        self.assertTrue(same_goal(LIVE_ORIGINAL, repair))

    def test_other_object_or_destination_is_drift(self):
        self.assertFalse(same_goal(LIVE_ORIGINAL, {"verb": "move", "targets": {
            "object": "blue chocolate box", "from": "table 1", "to": "table 3"}}))
        self.assertFalse(same_goal(LIVE_ORIGINAL, {"verb": "move", "targets": {
            "object": "red chocolate box", "from": "table 1", "to_table": "table 4"}}))

    def test_other_verb_or_missing_role_is_drift(self):
        self.assertFalse(same_goal(LIVE_ORIGINAL, {"verb": "dance", "targets": {
            "object": "red chocolate box", "from": "table 1", "to": "table 3"}}))
        self.assertFalse(same_goal(LIVE_ORIGINAL, {"verb": "move", "targets": {"object": "red chocolate box"}}))

    def test_values_are_compared_case_and_article_insensitively(self):
        self.assertTrue(same_goal(LIVE_ORIGINAL, {"verb": "Move", "targets": {
            "object": "The  Red chocolate box", "source": "table 2", "destination": "Table 3"}}))

    def test_list_targets_keep_the_old_comparison(self):
        self.assertTrue(same_goal({"verb": "go", "targets": ["kitchen"]}, {"verb": "go", "targets": ["Kitchen"]}))
        self.assertFalse(same_goal({"verb": "go", "targets": ["kitchen"]}, {"verb": "go", "targets": ["bedroom"]}))


class MixedFormTest(unittest.TestCase):
    """Fix log #128, live plan_repair4 9 Dec (logs/live/events.jsonl 18574): original roles {object, from, to}, the
    repair listed only ["red_chocolate_box"] and was rejected whatever its steps did."""
    LIVE_REPAIR = {"verb": "move", "targets": ["red_chocolate_box"]}
    TO_3 = [{"id": "r1", "tool": "transfer_chocolate_box", "args": {"colour": "red", "from_table": 2, "to_table": 3}}]

    def test_listed_object_with_steps_to_the_same_destination_is_the_same_goal(self):
        self.assertTrue(same_goal(LIVE_ORIGINAL, self.LIVE_REPAIR, self.TO_3))

    def test_destination_must_be_confirmed_by_the_steps(self):
        self.assertFalse(same_goal(LIVE_ORIGINAL, self.LIVE_REPAIR))                 # no steps: not confirmed
        self.assertFalse(same_goal(LIVE_ORIGINAL, self.LIVE_REPAIR, [
            {"id": "r1", "tool": "transfer_chocolate_box", "args": {"colour": "red", "from_table": 2, "to_table": 4}}]))
        self.assertFalse(same_goal(LIVE_ORIGINAL, self.LIVE_REPAIR, self.TO_3 + [
            {"id": "r2", "tool": "transfer_chocolate_box", "args": {"colour": "red", "from_table": 3, "to_table": 1}}]))
        self.assertFalse(same_goal(LIVE_ORIGINAL, self.LIVE_REPAIR, [
            {"id": "r1", "tool": "go_to_table", "args": {"table": 3}}]))            # "table" names no role

    def test_a_listed_name_outside_the_original_is_drift(self):
        self.assertFalse(same_goal(LIVE_ORIGINAL, {"verb": "move", "targets": ["blue chocolate box"]}, self.TO_3))
        self.assertFalse(same_goal(LIVE_ORIGINAL, {"verb": "move", "targets": []}, self.TO_3))
        self.assertFalse(same_goal(LIVE_ORIGINAL, {"verb": "push", "targets": ["red chocolate box"]}, self.TO_3))

    def test_listed_object_and_destination_need_no_step_check(self):
        self.assertTrue(same_goal(LIVE_ORIGINAL, {"verb": "move", "targets": ["red chocolate box", "table 3"]}))
        self.assertFalse(same_goal(LIVE_ORIGINAL, {"verb": "move", "targets": ["red chocolate box", "table 4"]}))


class ListOriginalTest(unittest.TestCase):
    """Fix log #139, live plan_repair6 14 Dec (`plan_repair_20261214T174828Z`): the original listed the object and kept
    the tables in its constraints, the repair named roles; the same goal was rejected as drift."""
    ORIGINAL = {"verb": "move", "targets": ["red chocolate box"], "constraints": {"from_table": 1, "to_table": 3}, "negations": []}

    @staticmethod
    def repair(to="table 3", **other):
        return {"verb": "move", "targets": {"object": "red chocolate box", "from": "table 1", "to": to, **other},
                "constraints": None, "negations": None}

    STEPS = [{"id": "step2b", "tool": "survey_boxes", "args": {"table": 1}},
             {"id": "step3b", "tool": "transfer_chocolate_box",
              "args": {"colour": "red", "from_table": 1, "to_table": 3, "experimental": True}}]

    def test_live_repair_is_the_same_goal(self):
        self.assertTrue(same_goal(self.ORIGINAL, self.repair(), self.STEPS))

    def test_other_destination_object_or_role_is_drift(self):
        self.assertFalse(same_goal(self.ORIGINAL, self.repair(to="table 4"), self.STEPS))
        self.assertFalse(same_goal(self.ORIGINAL, self.repair(object="blue chocolate box"), self.STEPS))
        self.assertFalse(same_goal(self.ORIGINAL, self.repair(via="bathroom"), self.STEPS))

    def test_steps_to_another_destination_are_drift(self):
        steps = self.STEPS + [{"id": "x", "tool": "transfer_chocolate_box", "args": {"from_table": 3, "to_table": 4}}]
        self.assertFalse(same_goal(self.ORIGINAL, self.repair(), steps))

    def test_a_new_destination_the_original_never_named_is_drift(self):
        original = {"verb": "move", "targets": ["red chocolate box"]}
        self.assertFalse(same_goal(original, self.repair(), self.STEPS))

    def test_a_destination_the_repair_leaves_out_needs_the_steps(self):
        repair = {"verb": "move", "targets": {"object": "red chocolate box"}}
        self.assertTrue(same_goal(self.ORIGINAL, repair, self.STEPS))
        self.assertFalse(same_goal(self.ORIGINAL, repair))

    def test_two_lists_with_different_destinations_are_drift(self):
        other = {**self.ORIGINAL, "constraints": {"from_table": 2, "to_table": 4}}
        self.assertFalse(same_goal(self.ORIGINAL, other))
        self.assertTrue(same_goal(self.ORIGINAL, {**self.ORIGINAL, "constraints": {"from_table": 2, "to_table": "table 3"}}))


class ListedTablesTest(unittest.TestCase):
    """Fix log #142, live plan_repair7 14 Dec (`plan_repair_20261214T200846Z`): the original listed the object and both
    tables, the repair listed the object and kept the tables in its constraints; the same goal was rejected as drift."""
    ORIGINAL = {"verb": "move", "targets": ["red chocolate box", "table 1", "table 3"], "constraints": None, "negations": None}

    @staticmethod
    def repair(obj="red chocolate box", **constraints):
        return {"verb": "move", "targets": [obj], "constraints": constraints, "negations": []}

    @staticmethod
    def steps(to):
        return [{"id": "10", "tool": "go_to_table", "args": {"table": 1}},
                {"id": "12", "tool": "transfer_chocolate_box", "args": {"colour": "red", "from_table": 1, "to_table": to}}]

    def test_live_repair_is_the_same_goal(self):
        self.assertTrue(same_goal(self.ORIGINAL, self.repair(**{"from": "table 1", "to": "table 3"}), self.steps(3)))

    def test_swapped_or_other_tables_object_or_steps_are_drift(self):
        for repair, to in ((self.repair(**{"from": "table 3", "to": "table 1"}), 1),
                           (self.repair(**{"from": "table 1", "to": "table 4"}), 4),
                           (self.repair(**{"from": "table 1", "to": "table 3"}), 4),
                           (self.repair("blue chocolate box", **{"from": "table 1", "to": "table 3"}), 3),
                           (self.repair(**{"from": "table 1", "to": "table 3", "via": "bathroom"}), 3)):
            with self.subTest(repair=repair, to=to):
                self.assertFalse(same_goal(self.ORIGINAL, repair, self.steps(to)))
        self.assertFalse(same_goal(self.ORIGINAL, self.repair(**{"from": "table 1", "to": "table 3"})))


class DestinationFromStepsTest(unittest.TestCase):
    """Fix log #143, live plan_repair8 14 Dec (`plan_repair_20261214T204733Z`): the original goal named only the box, its
    transfer step named table 3; the right repair (bring the box home, then transfer) was rejected as drift."""
    ORIGINAL = {"verb": "move", "targets": ["red chocolate box"], "constraints": [], "negations": []}
    FIRST = [{"args": {"table": 1}}, {"args": {"colour": "red", "from_table": 1, "to_table": 3, "experimental": True}},
             {"args": {"table": 3}}]

    @staticmethod
    def repair(to, obj="red chocolate box"):
        return {"verb": "move", "targets": {"object": obj, "from": "table 1", "to": f"table {to}"},
                "constraints": None, "negations": None}

    @staticmethod
    def steps(to):
        return [{"id": "r1", "tool": "recover_missing_boxes", "args": {"table": 1, "experimental": True}},
                {"id": "r3", "tool": "transfer_chocolate_box", "args": {"colour": "red", "from_table": 1, "to_table": to}}]

    def test_live_repair_is_the_same_goal(self):
        self.assertTrue(same_goal(self.ORIGINAL, self.repair(3), self.steps(3), self.FIRST))

    def test_other_destination_or_object_is_drift(self):
        self.assertFalse(same_goal(self.ORIGINAL, self.repair(4), self.steps(4), self.FIRST))
        self.assertFalse(same_goal(self.ORIGINAL, self.repair(3), self.steps(4), self.FIRST))
        self.assertFalse(same_goal(self.ORIGINAL, self.repair(3, "blue chocolate box"), self.steps(3), self.FIRST))

    def test_no_or_two_original_destinations_stay_drift(self):
        self.assertFalse(same_goal(self.ORIGINAL, self.repair(3), self.steps(3)))
        self.assertFalse(same_goal(self.ORIGINAL, self.repair(3), self.steps(3), self.FIRST + [{"args": {"to_table": 4}}]))


class RepairAcceptedTest(unittest.TestCase):
    PLAN = {"goal": "go to the kitchen", "goal_struct": {"verb": "go", "targets": {"object": "robot", "to": "kitchen"}},
            "steps": [{"id": "s1", "tool": "go_to_object", "args": {"name": "no such thing"}, "on_fail": "repair"}]}

    def run_with(self, repair):
        s = session()
        agent = agent_for(s, ScriptedPlanner(repair), "")
        agent._plan = lambda instruction: Plan.from_dict(self.PLAN)   # skip validation of the deliberately bad plan
        return s, agent.run("go to the kitchen")

    def test_repair_with_renamed_roles_runs(self):
        repair = {"goal": "go to the kitchen", "goal_struct": {"verb": "go", "targets": {"item": "robot",
                                                                                         "destination": "kitchen"}},
                  "steps": [{"id": "r1", "tool": "go_to_room", "args": {"room": "kitchen"}}]}
        s, rr = self.run_with(repair)
        self.assertEqual(rr.metrics["drift_rejected"], 0)
        self.assertTrue(rr.success, rr.steps)
        self.assertEqual(s._pose()["room"], "kitchen")

    def test_repair_to_another_destination_is_still_rejected(self):
        repair = {"goal": "go to the bedroom", "goal_struct": {"verb": "go", "targets": {"object": "robot",
                                                                                         "to": "bedroom"}},
                  "steps": [{"id": "r1", "tool": "go_to_room", "args": {"room": "bedroom"}}]}
        s, rr = self.run_with(repair)
        self.assertEqual(rr.metrics["drift_rejected"], 1)
        self.assertFalse(rr.success)
        self.assertNotEqual(s._pose()["room"], "bedroom")


if __name__ == "__main__":
    unittest.main()
