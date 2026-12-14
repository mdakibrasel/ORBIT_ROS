"""Code checks for the meta-tool runtime pieces that need neither a robot nor a network (NO LLM call, NO Webots).
The executor's full plan->execute->verify->repair path is exercised LIVE in M.10 (that is the honest place for it)."""
import io, json, os, unittest
from contextlib import redirect_stdout
from unittest import mock
from orbit_ros.nao.humanoid import HUMANOID_TOOLS
from orbit_ros.metatool import prompts, guard as g
from orbit_ros.metatool.trace import Trace


class TestRoomDialog(unittest.TestCase):
    def test_clarifies_then_resolves_a_room(self):
        from orbit_ros.nao.room_requests import RoomDialog, ROOM_QUESTION
        dialog = RoomDialog()
        self.assertEqual(dialog.resolve("Please go to the room."), (None, ROOM_QUESTION))
        self.assertEqual(dialog.resolve("bedroom"), ("go to the bedroom", ""))
        self.assertEqual(dialog.resolve("go to the bathroom"), ("go to the bathroom", ""))

    def test_dining_alias_and_unrelated_new_request(self):
        from orbit_ros.nao.room_requests import RoomDialog, DINING_NOTE
        dialog = RoomDialog()
        dialog.resolve("go to room")
        self.assertEqual(dialog.resolve("dining area"), ("go to the kitchen", DINING_NOTE))
        self.assertEqual(dialog.resolve("go to the dining room"), ("go to the kitchen", DINING_NOTE))
        dialog.resolve("go to the room")
        self.assertEqual(dialog.resolve("stop the robot"), ("stop the robot", ""))
        self.assertEqual(dialog.resolve("bedroom"), ("bedroom", ""))

    def test_polite_room_selection(self):
        from orbit_ros.nao.room_requests import RoomDialog, DINING_NOTE
        dialog = RoomDialog()
        dialog.resolve("go to the room")
        self.assertEqual(dialog.resolve("the bedroom please!"), ("go to the bedroom", ""))
        dialog.resolve("go to the room")
        self.assertEqual(dialog.resolve("please dining area"), ("go to the kitchen", DINING_NOTE))

    def test_preview_followup_does_not_execute(self):
        import orbit_chat
        mcp = mock.Mock()
        mcp.server_info = {"name": "test", "version": "1"}
        mcp.instructions = ""
        mcp.tools = []
        mcp.call.side_effect = [
            json.dumps({"status": "deferred", "message": "Which room?"}),
            json.dumps({"status": "ok", "preview_status": "reachable", "estimated_walk_m": 2}),
        ]
        model = mock.Mock(model="test")
        with (mock.patch.object(orbit_chat, "load_env"),
              mock.patch.object(orbit_chat, "ChatModel", return_value=model),
              mock.patch.object(orbit_chat, "McpConnection", return_value=mcp),
              mock.patch("builtins.input", side_effect=["/preview go to the room", "bedroom please", "quit"]),
              redirect_stdout(io.StringIO())):
            self.assertEqual(orbit_chat.main(["--mode", "plan"]), 0)
        self.assertEqual(mcp.call.call_args_list, [
            mock.call("preview_task", {"instruction": "go to the room"}),
            mock.call("preview_task", {"instruction": "go to the bedroom"}),
        ])
        mcp.close.assert_called_once()

    def test_plan_response_preserves_deferred_question_and_failure(self):
        import orbit_chat
        mcp = mock.Mock()
        mcp.call.return_value = json.dumps({
            "status": "deferred", "result": {"success": False, "said": ["Is a person nearby?"],
                                              "plan": {"feasible": False, "refusal_reason": "deferred: safety"}},
        })
        self.assertEqual(orbit_chat.plan_turn(mcp, "help"), "Is a person nearby?")
        mcp.call.return_value = json.dumps({
            "status": "failed", "result": {"success": False, "status": "failed",
                                            "said": ["The first step was completed."], "plan": {}},
        })
        with redirect_stdout(io.StringIO()):
            answer = orbit_chat.plan_turn(mcp, "go")
        self.assertIn("failed", answer)
        self.assertIn("first step", answer)


class _Pose:
    """A tiny stand-in session exposing only _pose()/stopped/memory for the loop-guard digest (no robot, no motion)."""
    def __init__(self, x=4.8, y=3.1, yaw=180.0, fallen=False, stopped=False):
        self._p = {"x": x, "y": y, "yaw_deg": yaw, "fallen": fallen, "room": "living_room"}
        self.stopped = stopped; self.memory = None
    def _pose(self): return dict(self._p)
    def move(self, dx, dy): self._p["x"] += dx; self._p["y"] += dy


class TestPrompts(unittest.TestCase):
    def test_catalogue_and_system_prompt(self):
        cat = prompts.tool_catalogue(HUMANOID_TOOLS)
        self.assertIn("go_to_room(", cat); self.assertIn("[", cat)   # risk tag present
        sysp = prompts.system_prompt(HUMANOID_TOOLS)
        self.assertIn("ONE complete plan", sysp); self.assertIn("feasible", sysp)
        self.assertIn("any language supported", sysp)
        self.assertIn("Keep tool names, argument keys, enum values", sysp)

    def test_system_prompt_names_no_phantom_tools(self):
        # the prompt must not instruct the model to use tools that are not in the registry
        sysp = prompts.system_prompt(HUMANOID_TOOLS)
        for phantom in ("remember_place", "find_object"):
            self.assertNotIn(phantom, sysp, f"prompt references non-existent tool {phantom!r}")

    def test_refine_prompt_lists_issues(self):
        class I:  # a plain issue-like object
            code, step, msg, hint = "ARG_RANGE", "s1", "walk_forward.steps must be in 1..6", "use 1..6"
        txt = prompts.refine_prompt([I()])
        self.assertIn("ARG_RANGE", txt); self.assertIn("use 1..6", txt)

    def test_user_prompt_has_memory_and_facts(self):
        u = prompts.user_prompt("go to the kitchen", {"room": "living_room"}, "MEMORY: nothing", {"upright", "not_stopped"})
        self.assertIn("go to the kitchen", u); self.assertIn("MEMORY", u); self.assertIn("upright", u)

    def test_user_prompt_has_scene_observed_inferred_unknown(self):
        scene = ("Observed:\n- room=living_room\nInferred:\n- visible room relations\n"
                 "Unknown:\n- {\"object_classifier\":\"not implemented\"}")
        u = prompts.user_prompt("inspect the kitchen", {}, "", set(), scene_brief=scene)
        self.assertIn("Scene context", u)
        self.assertIn("Observed:", u)
        self.assertIn("Inferred:", u)
        self.assertIn("Unknown:", u)


class TestLoopGuard(unittest.TestCase):
    def test_blocks_third_identical_no_state_change(self):
        s = _Pose(); lg = g.LoopGuard()
        for _ in range(2):
            ok, _ = lg.check("get_pose", {}, s); self.assertTrue(ok); lg.record("get_pose", {}, s)
        ok, why = lg.check("get_pose", {}, s)
        self.assertFalse(ok); self.assertIn("loop", why)

    def test_state_change_resets_the_block(self):
        s = _Pose(); lg = g.LoopGuard()
        for _ in range(2):
            lg.check("walk_forward", {"steps": 1}, s); lg.record("walk_forward", {"steps": 1}, s); s.move(0.3, 0)
        ok, _ = lg.check("walk_forward", {"steps": 1}, s)   # state changed each time -> not the same fingerprint
        self.assertTrue(ok)

    def test_ababa_oscillation_blocked(self):
        # Distinct args each call so the identical-fingerprint rule does NOT fire; isolate the A-B-A-B-A tool-identity pattern.
        s = _Pose(); lg = g.LoopGuard()
        seq = [("turn", {"degrees": 40}), ("walk_forward", {"steps": 1}), ("turn", {"degrees": 60}),
               ("walk_forward", {"steps": 2})]
        for t, a in seq:
            ok, _ = lg.check(t, a, s); self.assertTrue(ok); lg.record(t, a, s); s.move(0.05, 0.0)
        ok, why = lg.check("turn", {"degrees": 180}, s)   # completes turn-walk-turn-walk-turn
        self.assertFalse(ok); self.assertIn("oscillat", why)

    def test_budgets(self):
        lg = g.LoopGuard(budget=g.Budget(tool_calls=1, llm_calls=1, repairs=1, seconds=1000))
        lg.tool_calls = 2
        self.assertIsNotNone(lg.over_budget(0, 0, 0))


class TestTraceMetrics(unittest.TestCase):
    def test_counts_and_metrics(self):
        tr = Trace()
        tr.event("tool", status="ok"); tr.event("tool", status="rejected"); tr.event("guard", blocked=True)
        tr.event("llm"); tr.event("verify", ok=True)
        m = tr.metrics()
        self.assertEqual(m["tool_calls"], 2); self.assertEqual(m["blocked_calls"], 1)
        self.assertEqual(m["invalid_pct"], 50.0); self.assertEqual(m["verified_steps"], 1)

    def test_evidence_capture_is_opt_in_and_fake_sessions_are_not_live(self):
        from orbit_ros.metatool.executor import MetaToolAgent

        agent = MetaToolAgent.__new__(MetaToolAgent)
        agent.tr = Trace()
        agent.s = type("FakeSession", (), {"sim": "fake"})()
        agent.llm = None
        previous = os.environ.pop("ORBIT_EVIDENCE_CAPTURE", None)
        try:
            agent._capture_event("04_Task_Execution", "test", label="disabled")
            self.assertEqual(agent.tr.records, [])
            os.environ["ORBIT_EVIDENCE_CAPTURE"] = "1"
            agent._capture_event("04_Task_Execution", "test", label="fake")
            self.assertEqual(agent.tr.records[0]["event"], "evidence_capture")
            self.assertEqual(agent.tr.records[0]["status"], "NOT TESTED")
        finally:
            if previous is None:
                os.environ.pop("ORBIT_EVIDENCE_CAPTURE", None)
            else:
                os.environ["ORBIT_EVIDENCE_CAPTURE"] = previous


class TestResultCertificate(unittest.TestCase):
    def test_run_result_certificate_shape(self):
        from orbit_ros.metatool.executor import RunResult
        certificate = {
            "schema": "orbit.task_certificate/v1",
            "success": True,
            "status": "done",
            "goal": "go to the kitchen",
            "revision": 0,
            "steps": [{"id": "s1", "tool": "go_to_room", "status": "done", "result_status": "ok"}],
            "metrics": {"tool_calls": 1, "replans": 0},
            "root_causes": [],
            "final_pose": {"x": 3.9, "y": 5.8, "yaw_deg": 180, "fallen": False},
            "safety": {"deterministic_guard_applied": True},
        }
        rr = RunResult(success=True, status="done", plan={"goal": "go to the kitchen"}, steps=certificate["steps"],
                       said=[], metrics=certificate["metrics"], certificate=certificate)
        self.assertEqual(rr.certificate["schema"], "orbit.task_certificate/v1")
        self.assertTrue(rr.certificate["safety"]["deterministic_guard_applied"])

    def test_mcp_result_includes_certificate(self):
        from orbit_ros.nao.mcp_server import _runresult_dict
        from orbit_ros.metatool.executor import RunResult
        rr = RunResult(success=False, status="failed", plan={}, steps=[], said=[],
                       metrics={"tool_calls": 1}, certificate={"schema": "orbit.task_certificate/v1", "success": False})
        payload = _runresult_dict(rr)
        self.assertIn("certificate", payload)
        self.assertEqual(payload["certificate"]["schema"], "orbit.task_certificate/v1")


class TestSpecialistCoordinator(unittest.TestCase):
    def test_advisory_coordination_never_moves_robot(self):
        from orbit_ros.nao.humanoid import HumanoidSession
        from orbit_ros.nao.robot_agents import MultiAgentCoordinator
        s = HumanoidSession(sim="fake", log_dir=False, memory=False)
        s.load_scene("living_room")
        before = s._pose()
        result = MultiAgentCoordinator(s).coordinate("Go to the kitchen.", execute=False)
        after = s._pose()
        self.assertFalse(result["execute_requested"])
        self.assertEqual(before, after)
        self.assertEqual(result["agents"]["navigation"]["action"], "go_to_room")
        self.assertEqual(result["agents"]["safety"]["decision"], "AUTHORIZE")
        self.assertTrue(result["agents"]["safety"]["deterministic_guard_required"])


class TestLlmModeBookkeeping(unittest.TestCase):
    def test_mode_order_and_rejection_memory(self):
        from orbit_ros.metatool import llm_io
        llm_io._REJECTED_MODE.clear()
        c = llm_io.LlmClient.__new__(llm_io.LlmClient)   # no network, no env
        c.provider, c.model = "groq", "m"
        self.assertEqual(c._modes({"x": 1}), ["json_schema", "json_object", "text"])
        llm_io._REJECTED_MODE[("groq", "m")] = {"json_schema"}
        self.assertEqual(c._modes({"x": 1}), ["json_object", "text"])
        self.assertEqual(c._modes(None), ["json_object", "text"])   # no schema -> skip json_schema


if __name__ == "__main__":
    unittest.main()
