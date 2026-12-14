import os
import tempfile
import unittest
import json
from unittest import mock

from orbit_ros.nao.experiment_manifest import fingerprint, save_manifest, validate


class TestExperimentManifest(unittest.TestCase):
    def test_valid_manifest_normalizes_defaults(self):
        ok, issues, data = validate({
            "name": "memory_navigation",
            "scenario": {"instruction": "go to the kitchen", "start_room": "living_room"},
            "planner": {"mode": "closed_loop", "provider": "groq"},
            "memory": {"enabled": True, "retrieval": True, "write": True},
            "limits": {"max_tool_calls": 20, "max_repairs": 2, "timeout_s": 300},
            "evaluation": {"metrics": ["success", "replans"]},
            "seed": 17,
        })
        self.assertTrue(ok, issues)
        self.assertEqual(data["memory"]["enabled"], True)
        self.assertEqual(data["planner"]["mode"], "closed_loop")

    def test_invalid_manifest_is_rejected(self):
        ok, issues, _ = validate({
            "name": "",
            "scenario": {},
            "memory": {"enabled": "yes"},
            "limits": {"max_tool_calls": 0},
        })
        self.assertFalse(ok)
        self.assertGreater(len(issues), 0)

    def test_planner_metadata_types_are_validated(self):
        ok, issues, _ = validate({
            "name": "bad_planner",
            "scenario": {"instruction": {"task": "go to kitchen"}},
            "planner": {"mode": 1, "provider": ["groq"], "model": 42},
        })
        self.assertFalse(ok)
        self.assertTrue(any("scenario.instruction" in issue for issue in issues))
        self.assertTrue(any("planner.mode" in issue for issue in issues))
        self.assertTrue(any("planner.provider" in issue for issue in issues))
        self.assertTrue(any("planner.model" in issue for issue in issues))

    def test_zero_repairs_is_valid_for_open_loop_trials(self):
        ok, issues, data = validate({
            "name": "no_repair_trial",
            "scenario": {"instruction": "go to the kitchen"},
            "limits": {"max_tool_calls": 10, "max_repairs": 0, "timeout_s": 60},
        })
        self.assertTrue(ok, issues)
        self.assertEqual(data["limits"]["max_repairs"], 0)

    def test_max_repairs_must_be_an_integer(self):
        ok, issues, _ = validate({
            "name": "fractional_repairs",
            "scenario": {"instruction": "go to the kitchen"},
            "limits": {"max_tool_calls": 10, "max_repairs": 1.5, "timeout_s": 60},
        })
        self.assertFalse(ok)
        self.assertTrue(any("max_repairs" in issue for issue in issues))

    def test_fingerprint_is_deterministic(self):
        data = {"b": 2, "a": 1}
        self.assertEqual(fingerprint(data), fingerprint({"a": 1, "b": 2}))

    def test_save_creates_local_json(self):
        with tempfile.TemporaryDirectory() as td:
            result = save_manifest({
                "name": "scene_trial",
                "scenario": {"instruction": "inspect the kitchen"},
                "seed": 11,
            }, directory=td)
            self.assertEqual(result["status"], "ok")
            self.assertTrue(os.path.isfile(result["path"]))

    def test_manifest_runner_creates_trial_record(self):
        from tools.run_experiment import run
        with tempfile.TemporaryDirectory() as td:
            manifest_path = os.path.join(td, "manifest.json")
            with open(manifest_path, "w", encoding="utf-8") as f:
                json.dump({
                    "name": "fake_scene_trial",
                    "scenario": {"sim": "fake", "start_room": "living_room",
                                 "instruction": "inspect the living room"},
                    "memory": {"enabled": False},
                    "limits": {"max_tool_calls": 10, "max_repairs": 1, "timeout_s": 60},
                }, f)
            result = run(manifest_path, out_dir=os.path.join(td, "out"))
            self.assertEqual(result["status"], "ok")
            self.assertTrue(os.path.isfile(result["path"]))
            with open(result["path"], "r", encoding="utf-8") as f:
                trial = json.load(f)
            self.assertEqual(trial["schema"], "orbit.experiment_trial/v1")
            self.assertIn("observed", trial["scene"])
            self.assertEqual(trial["execution_status"], "not_executed")

    def test_webots_manifest_runner_acquires_and_releases_controller_lock(self):
        from tools.run_experiment import run

        class LiveSession:
            def __init__(self, **_kwargs):
                self.sim = "webots"
                self.replans = 0
                self.calls = {"total": 0}
            def load_scene(self, _room): pass
            def _pose(self): return {"x": 1.0, "y": 2.0, "yaw_deg": 90.0, "room": "living_room"}
            def scene_graph(self, include_memory=False): return {"observed": {}, "inferred": {}}

        with tempfile.TemporaryDirectory() as td:
            manifest_path = os.path.join(td, "manifest.json")
            with open(manifest_path, "w", encoding="utf-8") as f:
                json.dump({
                    "name": "webots_lock_trial",
                    "scenario": {"sim": "webots", "start_room": "living_room"},
                    "memory": {"enabled": False},
                    "limits": {"max_tool_calls": 10, "timeout_s": 60},
                }, f)
            held_lock = mock.Mock()
            with mock.patch("orbit_mcp_server._WebotsControllerLock") as lock_factory, \
                 mock.patch("tools.run_experiment.HumanoidSession", side_effect=LiveSession), \
                 mock.patch("tools.run_experiment.capture_session",
                            return_value={"status": "ok", "screenshot": "frame.png", "metadata": "frame.json"}):
                lock_factory.return_value.acquire.return_value = held_lock
                result = run(manifest_path, out_dir=os.path.join(td, "out"))

        self.assertEqual(result["status"], "ok")
        lock_factory.return_value.acquire.assert_called_once_with()
        held_lock.release.assert_called_once_with()

    def test_webots_manifest_runner_stops_if_controller_lock_is_held(self):
        from tools.run_experiment import run

        with tempfile.TemporaryDirectory() as td:
            manifest_path = os.path.join(td, "manifest.json")
            with open(manifest_path, "w", encoding="utf-8") as f:
                json.dump({
                    "name": "webots_locked_trial",
                    "scenario": {"sim": "webots", "start_room": "living_room"},
                }, f)
            with mock.patch("orbit_mcp_server._WebotsControllerLock") as lock_factory, \
                 mock.patch("tools.run_experiment.HumanoidSession") as session_factory:
                lock_factory.return_value.acquire.side_effect = RuntimeError("controller already locked")
                with self.assertRaisesRegex(RuntimeError, "controller already locked"):
                    run(manifest_path, out_dir=os.path.join(td, "out"))

        session_factory.assert_not_called()

    def test_manifest_runner_executes_guarded_actions(self):
        from tools.run_experiment import run
        with tempfile.TemporaryDirectory() as td:
            manifest_path = os.path.join(td, "manifest.json")
            with open(manifest_path, "w", encoding="utf-8") as f:
                json.dump({
                    "name": "fake_action_trial",
                    "scenario": {
                        "sim": "fake",
                        "start_room": "living_room",
                        "instruction": "move safely",
                        "actions": [
                            {"tool": "walk_forward", "args": {"steps": 1}},
                            {"tool": "turn", "args": {"direction": "left", "degrees": 40}},
                        ],
                    },
                    "limits": {"max_tool_calls": 10, "timeout_s": 60},
                }, f)
            result = run(manifest_path, out_dir=os.path.join(td, "out"))
            self.assertEqual(result["status"], "ok")
            self.assertEqual(result["trial"]["execution_status"], "completed")
            self.assertTrue(result["trial"]["executed"])
            self.assertEqual(len(result["trial"]["actions"]), 2)
            self.assertEqual(result["trial"]["failures"], [])

    def test_closed_loop_manifest_runs_through_mcp_and_captures_correlated_evidence(self):
        from tools.run_experiment import run

        class LiveSession:
            sim = "webots"
            replans = 1
            calls = {"total": 1}
            def load_scene(self, _room): pass
            def _pose(self): return {"x": 1.0, "y": 2.0, "yaw_deg": 90.0, "room": "living_room"}
            def scene_graph(self, include_memory=False): return {"observed": {}, "inferred": {}}

        with tempfile.TemporaryDirectory() as td:
            manifest_path = os.path.join(td, "manifest.json")
            with open(manifest_path, "w", encoding="utf-8") as f:
                json.dump({
                    "name": "closed_loop_capture",
                    "scenario": {
                        "sim": "webots",
                        "instruction": "go to the kitchen",
                    },
                    "planner": {"mode": "closed_loop", "provider": "groq", "model": "test-model"},
                    "limits": {"max_tool_calls": 10, "timeout_s": 60},
                }, f)
            fake_capture = {"status": "ok", "screenshot": "frame.png", "metadata": "frame.json"}
            held_lock = mock.Mock()
            with mock.patch("tools.run_experiment.HumanoidSession", return_value=LiveSession()), \
                 mock.patch("tools.run_experiment.capture_session", return_value=fake_capture) as capture, \
                 mock.patch("orbit_ros.nao.mcp_server.HumanoidMcpServer.call_tool",
                            return_value=({"status": "ok", "result": {"success": True}}, False)) as mcp_call, \
                 mock.patch("orbit_mcp_server._WebotsControllerLock") as lock_factory:
                lock_factory.return_value.acquire.return_value = held_lock
                result = run(manifest_path, out_dir=os.path.join(td, "out"))

        trial = result["trial"]
        self.assertEqual(trial["execution_status"], "completed")
        self.assertTrue(trial["experiment_id"])
        self.assertEqual(trial["llm_provider"], "groq")
        self.assertEqual(trial["llm_model"], "test-model")
        self.assertEqual(trial["evidence_status"], "captured")
        held_lock.release.assert_called_once_with()
        self.assertEqual([item["stage"] for item in trial["evidence"]],
                         ["initial", "action-01", "final"])
        self.assertTrue(all(item["experiment_id"] == trial["experiment_id"]
                            for item in trial["evidence"]))
        self.assertEqual(capture.call_count, 3)
        self.assertTrue(all(call.kwargs["experiment_id"] == trial["experiment_id"]
                            for call in capture.call_args_list))
        mcp_call.assert_called_once_with("plan_and_execute", {
            "instruction": "go to the kitchen", "provider": "groq", "model": "test-model"})

    def test_manifest_runner_preserves_action_failure(self):
        from tools.run_experiment import run
        with tempfile.TemporaryDirectory() as td:
            manifest_path = os.path.join(td, "manifest.json")
            with open(manifest_path, "w", encoding="utf-8") as f:
                json.dump({
                    "name": "fake_guard_trial",
                    "scenario": {
                        "sim": "fake",
                        "start_room": "living_room",
                        "actions": [{"tool": "walk_forward", "args": {"steps": 7}}],
                    },
                }, f)
            result = run(manifest_path, out_dir=os.path.join(td, "out"))
            trial = result["trial"]
            self.assertEqual(trial["execution_status"], "failed")
            self.assertEqual(trial["status"], "failed")
            self.assertEqual(trial["actions"][0]["result"]["status"], "rejected")
            self.assertEqual(trial["failures"][0]["status"], "rejected")

    def test_manifest_runner_applies_max_repairs_to_closed_loop_agent(self):
        from tools.run_experiment import _execute_actions

        class FakeSession:
            def _pose(self):
                return {"x": 1.0, "y": 2.0, "yaw_deg": 0.0}

        mcp = mock.Mock()
        mcp.call_tool.return_value = ({"status": "ok"}, False)
        with mock.patch("orbit_ros.nao.mcp_server.HumanoidMcpServer", return_value=mcp) as server:
            _execute_actions(
                FakeSession(), [{"tool": "plan_and_execute", "args": {"instruction": "go"}}],
                timeout_s=10, max_repairs=0)

        config = server.call_args.kwargs["metatool_config"]
        self.assertEqual(config.budget.repairs, 0)

    def test_manifest_runner_marks_last_action_timeout(self):
        from tools.run_experiment import run

        class FakeSession:
            sim = "fake"
            replans = 0
            calls = {"total": 1}
            def load_scene(self, _room): pass
            def _pose(self): return {"x": 1.0, "y": 2.0, "yaw_deg": 0.0, "room": "living_room"}
            def scene_graph(self, include_memory=False): return {"observed": {}, "inferred": {}}

        with tempfile.TemporaryDirectory() as td:
            manifest_path = os.path.join(td, "manifest.json")
            with open(manifest_path, "w", encoding="utf-8") as f:
                json.dump({
                    "name": "timed_out_trial",
                    "scenario": {
                        "sim": "fake",
                        "start_room": "living_room",
                        "actions": [{"tool": "walk_forward", "args": {"steps": 1}}],
                    },
                    "limits": {"max_tool_calls": 10, "timeout_s": 1},
                }, f)
            clock = [0.0]
            with mock.patch("tools.run_experiment.HumanoidSession", return_value=FakeSession()), \
                 mock.patch("orbit_ros.nao.mcp_server.HumanoidMcpServer.call_tool",
                            side_effect=lambda *_args: (clock.__setitem__(0, 2.0) or {"status": "ok"}, False)), \
                 mock.patch("tools.run_experiment.time.monotonic", side_effect=lambda: clock[0]):
                result = run(manifest_path, out_dir=os.path.join(td, "out"))

        trial = result["trial"]
        self.assertEqual(trial["execution_status"], "timed_out")
        self.assertEqual(trial["status"], "failed")
        self.assertTrue(any(failure.get("timed_out") for failure in trial["failures"]))

    def test_specialist_manifest_action_dispatches_fake_coordinator(self):
        from tools.run_experiment import run
        with tempfile.TemporaryDirectory() as td:
            manifest_path = os.path.join(td, "manifest.json")
            with open(manifest_path, "w", encoding="utf-8") as f:
                json.dump({
                    "name": "fake_specialist_trial",
                    "scenario": {
                        "sim": "fake",
                        "start_room": "living_room",
                        "instruction": "go to kitchen",
                        "actions": [{
                            "tool": "coordinate_agents",
                            "args": {"instruction": "go to kitchen", "execute": False},
                        }],
                    },
                    "limits": {"max_tool_calls": 10, "timeout_s": 60},
                }, f)
            result = run(manifest_path, out_dir=os.path.join(td, "out"))
            trial = result["trial"]
            self.assertEqual(trial["execution_status"], "completed")
            data = trial["actions"][0]["result"]["data"]
            self.assertFalse(data["execute_requested"])
            self.assertIn("navigation", data["agents"])

    def test_comparison_manifests_validate_and_match_seed(self):
        root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
        names = ("memory_off_kitchen", "memory_on_kitchen",
                 "direct_kitchen", "specialist_kitchen")
        for name in names:
            path = os.path.join(root, "manifests", name + ".json")
            with open(path, "r", encoding="utf-8") as f:
                raw = json.load(f)
            ok, issues, data = validate(raw)
            self.assertTrue(ok, (name, issues))
            self.assertEqual(data["seed"], 21)
            self.assertEqual(data["scenario"]["start_room"], "living_room")


if __name__ == "__main__":
    unittest.main()
