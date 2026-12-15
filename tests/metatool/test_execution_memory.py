"""Execution memory and plan conditioning of the meta-tool executor (kinematic fake robot, scripted planner: code checks
only; the live evidence is in docs/archive/PROJECT_AUDIT_20261204.md)."""
import json, os, tempfile, unittest

from orbit_ros.nao.humanoid import HUMANOID_TOOLS, HumanoidSession, FakeNao
from orbit_ros.metatool.executor import MetaToolAgent, Config
from orbit_ros.metatool.plan import Plan, Step
from orbit_ros.metatool import scratchpad


def session():
    s = HumanoidSession(sim="fake", log_dir=False, memory=False, backend=FakeNao())
    s.load_scene("living_room")
    return s


class ScriptedPlanner:
    """Returns the given plan dicts in order (repair/replan requests included); records the prompts it saw."""
    provider, model = "scripted", "scripted"

    def __init__(self, *plans):
        self.plans, self.prompts = list(plans), []

    def available(self): return True

    def plan(self, messages, schema, tools=None):
        self.prompts.append(messages[-1]["content"])
        d = self.plans.pop(0) if self.plans else None
        return d, json.dumps(d), "scripted"

    def metrics(self): return {"llm_calls": len(self.prompts)}


def agent_for(s, llm, pad_path):
    return MetaToolAgent(s, HUMANOID_TOOLS, llm=llm, config=Config(scratchpad_path=pad_path))


class TestScratchpad(unittest.TestCase):
    def test_scratchpad_is_persisted_with_observations(self):
        s = session()
        plan = {"goal": "go to the kitchen", "goal_struct": {"verb": "go", "targets": ["kitchen"]},
                "steps": [{"id": "s1", "tool": "go_to_room", "args": {"room": "kitchen"}},
                          {"id": "s2", "tool": "get_pose", "args": {}, "after": ["s1"]}]}
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "pad.json")
            rr = agent_for(s, ScriptedPlanner(plan), path).run("go to the kitchen")
            self.assertTrue(rr.success)
            pad = scratchpad.load(path)
            self.assertEqual(pad["status"], "done")
            self.assertEqual(pad["steps"]["s1"]["status"], "done")
            obs = pad["steps"]["s2"]["attempts"][-1]
            self.assertEqual(obs["status"], "ok"); self.assertEqual(obs["data"]["room"], "kitchen")   # copied from the tool
            self.assertEqual(rr.metrics["scratchpad"], path)


class TestRedundantCalls(unittest.TestCase):
    def test_identical_sensing_call_in_unchanged_state_is_reused(self):
        s = session()
        plan = {"goal": "where am I", "goal_struct": {"verb": "report", "targets": []},
                "steps": [{"id": "s1", "tool": "get_pose", "args": {}},
                          {"id": "s2", "tool": "scan_obstacles", "args": {}, "after": ["s1"]},
                          {"id": "s3", "tool": "get_pose", "args": {}, "after": ["s2"]}]}
        calls = []
        real = s.robot_call
        s.robot_call = lambda tool, args=None: (calls.append(tool), real(tool, args))[1]
        rr = agent_for(s, ScriptedPlanner(plan), "").run("where am I")
        self.assertTrue(rr.success)
        self.assertEqual(calls.count("get_pose"), 1)              # the second get_pose reused the first observation
        self.assertEqual(rr.metrics["reused_calls"], 1)

    def test_motion_invalidates_cached_observations(self):
        s = session()
        plan = {"goal": "pose, walk, pose", "goal_struct": {"verb": "go", "targets": ["kitchen"]},
                "steps": [{"id": "s1", "tool": "get_pose", "args": {}},
                          {"id": "s2", "tool": "go_to_room", "args": {"room": "kitchen"}, "after": ["s1"]},
                          {"id": "s3", "tool": "get_pose", "args": {}, "after": ["s2"]}]}
        calls = []
        real = s.robot_call
        s.robot_call = lambda tool, args=None: (calls.append(tool), real(tool, args))[1]
        rr = agent_for(s, ScriptedPlanner(plan), "").run("go to the kitchen")
        self.assertTrue(rr.success)
        self.assertEqual(calls.count("get_pose"), 2)
        self.assertEqual(rr.metrics["reused_calls"], 0)


class TestReplanning(unittest.TestCase):
    def test_observation_that_invalidates_the_rest_triggers_a_replan_before_the_step_runs(self):
        s = session()
        plan = {"goal": "kitchen then bedroom", "goal_struct": {"verb": "go", "targets": ["kitchen", "bedroom"]},
                "steps": [{"id": "s1", "tool": "go_to_room", "args": {"room": "kitchen"}},
                          {"id": "s2", "tool": "go_to_room", "args": {"room": "bedroom"}, "after": ["s1"]}]}
        refusal = {"goal": "kitchen then bedroom", "feasible": False, "refusal_reason": "the robot was stopped", "steps": []}
        llm = ScriptedPlanner(plan, refusal, refusal, refusal)
        real, sent = s.robot_call, []

        def call(tool, args=None):
            sent.append((tool, dict(args or {})))
            r = real(tool, args)
            if tool == "go_to_room" and (args or {}).get("room") == "kitchen":
                s.stopped = True                     # observed after s1: stop latched; s2 requires not_stopped
            return r
        s.robot_call = call
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "pad.json")
            rr = agent_for(s, llm, path).run("go to the kitchen, then the bedroom")
            pad = scratchpad.load(path)
        self.assertFalse(rr.success)
        self.assertNotIn(("go_to_room", {"room": "bedroom"}), sent)            # the invalidated step never reached the robot
        self.assertIn("Observations:", llm.prompts[1])                         # the replan prompt carried the scratchpad
        self.assertIn("kitchen", llm.prompts[1])
        self.assertEqual(pad["replans"][0]["kind"], "observation")
        self.assertFalse(pad["replans"][0]["accepted"])

    def test_accepted_observation_replan_replaces_the_remaining_steps(self):
        s = session()
        plan = {"goal": "look then kitchen", "goal_struct": {"verb": "go", "targets": ["kitchen"]},
                "steps": [{"id": "s1", "tool": "get_pose", "args": {}},
                          {"id": "s2", "tool": "go_to_room", "args": {"room": "kitchen"}, "after": ["s1"]}]}
        repair = {"goal": "look then kitchen", "goal_struct": {"verb": "go", "targets": ["kitchen"]},
                  "steps": [{"id": "r1", "tool": "go_to_room", "args": {"room": "kitchen"}}]}
        llm = ScriptedPlanner(plan, repair)
        agent = agent_for(s, llm, "")
        checks = iter([[object()], []])               # the first re-check reports the rest invalid, then valid
        real_check = agent._remaining_invalid
        agent._remaining_invalid = lambda p: (lambda r: [type("I", (), {"msg": "stale", "as_dict": lambda self: {}})()] if r else [])(next(checks, []))
        rr = agent.run("look, then go to the kitchen")
        self.assertTrue(rr.success, rr.steps)
        self.assertEqual(rr.metrics["observation_replans"], 1)
        self.assertEqual([st["id"] for st in rr.steps], ["s1", "r1"])          # s2 superseded, never run
        self.assertEqual(s._pose()["room"], "kitchen")
        agent._remaining_invalid = real_check

    def test_repair_that_changes_the_goal_is_rejected(self):
        s = session()
        plan = {"goal": "go to the kitchen", "goal_struct": {"verb": "go", "targets": ["kitchen"]},
                "steps": [{"id": "s1", "tool": "go_to_object", "args": {"name": "no such thing"}, "on_fail": "repair"}]}
        drift = {"goal": "dance", "goal_struct": {"verb": "dance", "targets": []},
                 "steps": [{"id": "d1", "tool": "dance", "args": {}}]}
        llm = ScriptedPlanner(drift)
        agent = agent_for(s, llm, "")
        agent._plan = lambda instruction: Plan.from_dict(plan)    # skip validation of the deliberately bad first plan
        rr = agent.run("go to the kitchen")
        self.assertFalse(rr.success)
        self.assertEqual(rr.metrics["drift_rejected"], 1)
        self.assertNotIn("dance", [st["tool"] for st in rr.steps])


if __name__ == "__main__":
    unittest.main()


class TestCancelAndResume(unittest.TestCase):
    PLAN = {"goal": "go to the kitchen then the bedroom", "goal_struct": {"verb": "go", "targets": ["kitchen", "bedroom"]},
            "steps": [{"id": "s1", "tool": "go_to_room", "args": {"room": "kitchen"}},
                      {"id": "s2", "tool": "go_to_room", "args": {"room": "bedroom"}, "after": ["s1"]},
                      {"id": "s3", "tool": "get_pose", "args": {}, "after": ["s2"]}]}

    def _cancel_during(self, s, tool_room):
        """Cancel (as cancel_task does) while the step that walks to tool_room is running."""
        real = s.robot_call

        def call(tool, args):
            if args.get("room") == tool_room:
                s.cancel_task()
                return {"status": "cancelled", "message": "motion cancelled at a safe boundary", "data": s._pose()}
            return real(tool, args)
        s.robot_call = call
        return real

    def test_cancelled_step_ends_the_run_without_repair_and_resume_skips_done_steps(self):
        s = session()
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "pad.json")
            planner = ScriptedPlanner(self.PLAN)
            real = self._cancel_during(s, "bedroom")
            rr = agent_for(s, planner, path).run("go to the kitchen then the bedroom")
            self.assertEqual(rr.status, "cancelled")
            self.assertEqual(len(planner.prompts), 1)                    # planning only: no repair while latched
            snap = scratchpad.resumable(scratchpad.load(path))
            self.assertIsNotNone(snap)
            self.assertEqual({st["id"]: st["status"] for st in snap["plan"]["steps"]},
                             {"s1": "done", "s2": "pending", "s3": "pending"})
            # resume: clear the latch, then continue; s1 must not be called again
            s.robot_call = real
            self.assertEqual(s.resume_task()["status"], "ok")
            calls = []
            def counting(tool, args):
                calls.append((tool, args.get("room"))); return real(tool, args)
            s.robot_call = counting
            rr2 = agent_for(s, ScriptedPlanner(), path).resume(snap)
            self.assertTrue(rr2.success, rr2.steps)
            self.assertEqual(calls, [("go_to_room", "bedroom"), ("get_pose", None)])
            self.assertEqual(s._pose()["room"], "bedroom")
            self.assertIsNone(scratchpad.resumable(scratchpad.load(path)))   # finished runs are not resumable

    def test_completed_run_is_not_resumable(self):
        s = session()
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "pad.json")
            self.assertTrue(agent_for(s, ScriptedPlanner(self.PLAN), path).run("go").success)
            self.assertIsNone(scratchpad.resumable(scratchpad.load(path)))

    def test_from_dict_resets_progress_unless_resuming(self):
        d = {"steps": [{"id": "a", "tool": "get_pose", "status": "done"}, {"id": "b", "tool": "get_pose", "status": "running"}]}
        self.assertEqual([st.status for st in Plan.from_dict(d).steps], ["pending", "pending"])
        self.assertEqual([st.status for st in Plan.from_dict(d, keep_progress=True).steps], ["done", "pending"])


class TestAbortStepRejectedBeforeActing(unittest.TestCase):
    """Fix log #105 (live plan_repair_20261208T032619Z): a step marked on_fail "abort" that is REFUSED before anything
    moves is repaired; a step that acted and failed still aborts."""
    GOAL = {"goal": "go to the kitchen", "goal_struct": {"verb": "go", "targets": ["kitchen"]}}

    def _run(self, first_result):
        s = session()
        plan = {**self.GOAL, "steps": [{"id": "s1", "tool": "go_to_room", "args": {"room": "kitchen"}, "on_fail": "abort"}]}
        fixed = {**self.GOAL, "steps": [{"id": "f1", "tool": "go_to_room", "args": {"room": "kitchen"}}]}
        real, n = s.robot_call, {"calls": 0}

        def call(tool, args):
            n["calls"] += 1
            return first_result if n["calls"] == 1 else real(tool, args)
        s.robot_call = call
        llm = ScriptedPlanner(fixed)
        agent = agent_for(s, llm, "")
        agent._plan = lambda instruction: Plan.from_dict(plan)
        return agent.run("go to the kitchen"), s, llm

    def test_rejected_step_is_repaired(self):
        rr, s, llm = self._run({"status": "rejected", "message": "the plan's precondition no longer holds"})
        self.assertTrue(rr.success, rr.steps)
        self.assertEqual(len(llm.prompts), 1)                            # one repair request
        self.assertEqual(s._pose()["room"], "kitchen")

    def test_failed_step_that_acted_still_aborts(self):
        rr, s, llm = self._run({"status": "failed", "message": "stopped half way"})
        self.assertFalse(rr.success)
        self.assertEqual(rr.status, "aborted")
        self.assertEqual(llm.prompts, [])
