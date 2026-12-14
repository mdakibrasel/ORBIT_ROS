"""The executor's time budget limits execution, not provider waiting (kinematic fake robot, scripted planner).

Live 2026-12-05 (sweep results_live/allcmds_20261205T121800Z): Groq's daily token limit made the planner sleep on two
429 retry-after waits of several minutes; that time counted against the 900 s budget and the first step was aborted
before it ran, with no reason in the result."""
import json, time, unittest

from orbit_ros.nao.humanoid import HUMANOID_TOOLS, HumanoidSession, FakeNao
from orbit_ros.metatool.executor import MetaToolAgent, Config
from orbit_ros.metatool.guard import Budget

PLAN = {"goal": "go to the kitchen", "goal_struct": {"verb": "go", "targets": ["kitchen"]},
        "steps": [{"id": "1", "tool": "go_to_room", "args": {"room": "kitchen"}}]}


class RateLimitedPlanner:
    """Returns PLAN after 'sleeping on a rate limit' for `wait` seconds, recorded in wait_s like LlmClient."""
    provider, model = "scripted", "scripted"

    def __init__(self, wait):
        self.wait, self.wait_s, self.calls = wait, 0.0, 0

    def available(self): return True

    def plan(self, messages, schema, tools=None):
        self.calls += 1
        time.sleep(self.wait); self.wait_s += self.wait
        return PLAN, json.dumps(PLAN), "scripted"

    def metrics(self): return {"llm_calls": self.calls, "llm_wait_s": self.wait_s}


def session():
    s = HumanoidSession(sim="fake", log_dir=False, memory=False, backend=FakeNao())
    s.load_scene("living_room")
    return s


class TestBudgetExcludesRateLimitWaits(unittest.TestCase):
    def test_waiting_during_planning_does_not_abort_the_first_step(self):
        s = session()
        cfg = Config(scratchpad_path="", budget=Budget(seconds=1.0))
        rr = MetaToolAgent(s, HUMANOID_TOOLS, llm=RateLimitedPlanner(1.5), config=cfg).run("go to the kitchen")
        self.assertTrue(rr.success, rr.metrics)
        self.assertEqual(rr.status, "done")
        self.assertEqual(s._pose()["room"], "kitchen")

    def test_budget_still_stops_execution_and_says_why(self):
        s = session()
        cfg = Config(scratchpad_path="", budget=Budget(seconds=-1.0))
        rr = MetaToolAgent(s, HUMANOID_TOOLS, llm=RateLimitedPlanner(0.0), config=cfg).run("go to the kitchen")
        self.assertEqual(rr.status, "aborted")
        self.assertEqual(rr.metrics.get("abort_reason"), "time budget exceeded")
        self.assertEqual(rr.steps[0]["status"], "pending")      # nothing ran


if __name__ == "__main__":
    unittest.main()
