import os
import tempfile
import unittest
import base64
import json
import io
import subprocess
from unittest import mock
from contextlib import redirect_stdout

from orbit_ros.nao.screenshot import CATEGORIES, ScreenshotError, capture_supervisor, capture_session, ensure_evidence_dirs, validate_png


PNG_1X1 = base64.b64decode(
    "iVBORw0KGgoAAAANSUhEUgAAAAEAAAABCAQAAAC1HAwCAAAAC0lEQVR42mNk+A8AAQUBAScY42YAAAAASUVORK5CYII="
)


class Exporter:
    def __init__(self):
        self.calls = []

    def exportImage(self, path, quality):
        self.calls.append((path, quality))
        with open(path, "wb") as stream:
            stream.write(PNG_1X1)


class TestScreenshotCapture(unittest.TestCase):
    def test_relative_output_is_converted_to_absolute_before_export(self):
        with tempfile.TemporaryDirectory() as td:
            old_cwd = os.getcwd()
            try:
                os.chdir(td)
                path = os.path.join("nested", "frame.png")
                info = capture_supervisor(Exporter(), path)
                self.assertEqual(info["width"], 1)
                self.assertTrue(os.path.isfile(os.path.abspath(path)))
            finally:
                os.chdir(old_cwd)

    def test_supervisor_export_is_validated(self):
        with tempfile.TemporaryDirectory() as td:
            path = os.path.join(td, "frame.png")
            info = capture_supervisor(Exporter(), path)
            self.assertEqual(info["width"], 1)
            self.assertEqual(info["height"], 1)
            self.assertEqual(validate_png(path)["bytes"], len(PNG_1X1))

    def test_fake_session_cannot_create_live_screenshot(self):
        from orbit_ros.nao.humanoid import HumanoidSession
        with self.assertRaises(ScreenshotError):
            capture_session(HumanoidSession(sim="fake", log_dir=False, memory=False))

    def test_screenshot_metadata_carries_experiment_and_provider_identity(self):
        class WebotsNao:
            __module__ = "orbit_ros.nao.humanoid"
            def __init__(self): self.sup = Exporter()
            def getTime(self): return 12.5

        class LiveSession:
            sim = "webots"
            nao = WebotsNao()
            def _pose(self): return {"x": 1.0, "y": 2.0, "yaw_deg": 90.0}

        with tempfile.TemporaryDirectory() as td, mock.patch("orbit_ros.nao.screenshot.ROOT", td):
            result = capture_session(
                LiveSession(), scenario="trial", llm_provider="groq",
                llm_model="test-model", experiment_id="trial-42")
            with open(result["metadata"], encoding="utf-8") as stream:
                metadata = json.load(stream)
        self.assertEqual(metadata["experiment_id"], "trial-42")
        self.assertEqual(metadata["llm_provider"], "groq")
        self.assertEqual(metadata["llm_model"], "test-model")
        self.assertEqual(result["data"], metadata)

    def test_capture_evidence_shares_one_id_with_screenshot_metadata(self):
        from orbit_ros.nao.humanoid import HumanoidSession, FakeNao
        from orbit_ros.nao.mcp_server import HumanoidMcpServer
        session = HumanoidSession(sim="fake", log_dir=False, memory=False, backend=FakeNao())
        session.load_scene("living_room")
        server = HumanoidMcpServer(session, "evidence-test")
        evidence_tool = next(tool for tool in server.tool_defs() if tool["name"] == "capture_evidence")
        self.assertTrue({"experiment_id", "provider", "model"} <= set(evidence_tool["inputSchema"]["properties"]))
        with tempfile.TemporaryDirectory() as td, \
             mock.patch("orbit_ros.nao.humanoid.ROOT", td), \
             mock.patch("orbit_ros.nao.screenshot.capture_session", return_value={"status": "ok"}) as capture:
            result, is_error = server.call_tool("capture_evidence", {
                "label": "trial", "experiment_id": "trial-42",
                "provider": "groq", "model": "test-model"})
        self.assertFalse(is_error)
        self.assertEqual(result["data"]["experiment_id"], "trial-42")
        self.assertEqual(result["data"]["llm_provider"], "groq")
        self.assertEqual(result["data"]["llm_model"], "test-model")
        self.assertEqual(capture.call_args.kwargs["experiment_id"], "trial-42")
        self.assertEqual(capture.call_args.kwargs["llm_provider"], "groq")
        self.assertEqual(capture.call_args.kwargs["llm_model"], "test-model")

    def test_capture_cli_passes_experiment_metadata(self):
        from tools import capture_evidence as cli
        captured = {"status": "ok", "experiment_id": "trial-42"}
        output = io.StringIO()
        with mock.patch.object(cli, "HumanoidSession", return_value=object()), \
             mock.patch.object(cli, "capture_session", return_value=captured) as capture, \
             redirect_stdout(output):
            code = cli.main([
                "capture", "--worker", "--experiment-id", "trial-42",
                "--provider", "groq", "--model", "test-model",
            ])
        self.assertEqual(code, 0)
        self.assertEqual(capture.call_args.kwargs["experiment_id"], "trial-42")
        self.assertEqual(capture.call_args.kwargs["llm_provider"], "groq")
        self.assertEqual(capture.call_args.kwargs["llm_model"], "test-model")
        self.assertIn("trial-42", output.getvalue())

    def test_capture_cli_forwards_one_generated_experiment_id_to_worker(self):
        from tools import capture_evidence as cli
        output = io.StringIO()
        child = subprocess.CompletedProcess(args=[], returncode=0, stdout='{"status":"ok"}', stderr="")
        with mock.patch.object(cli.subprocess, "run", return_value=child) as run_child, \
             redirect_stdout(output):
            code = cli.main(["capture"])
        self.assertEqual(code, 0)
        command = run_child.call_args.args[0]
        self.assertEqual(command.count("--experiment-id"), 1)
        experiment_id = command[command.index("--experiment-id") + 1]
        self.assertEqual(len(experiment_id), 32)
        self.assertIn("--worker", command)

    def test_evidence_directory_layout(self):
        with tempfile.TemporaryDirectory() as td:
            root = ensure_evidence_dirs(td)
            for category in CATEGORIES:
                self.assertTrue(os.path.isdir(os.path.join(root, "screenshots", category)))
                self.assertTrue(os.path.isdir(os.path.join(root, "metadata", category)))
            self.assertTrue(os.path.isdir(os.path.join(root, "manifests")))

    def test_task_capture_dispatches_coordinate_agents(self):
        from tools.capture_evidence import execute_task_tool, task_execution_status
        from orbit_ros.nao.humanoid import HumanoidSession
        session = HumanoidSession(sim="fake", log_dir=False, memory=False)
        session.load_scene("living_room")
        result = execute_task_tool(session, "coordinate_agents", {
            "instruction": "inspect the kitchen",
            "execute": False,
        })
        self.assertEqual(result["status"], "ok")
        self.assertFalse(result["execute_requested"])
        self.assertEqual(task_execution_status("coordinate_agents", {"execute": False}, result), "NOT TESTED")

    def test_nested_coordinate_failure_is_not_reported_as_success(self):
        from tools.capture_evidence import task_execution_status
        result = {"status": "ok", "agents": {"execution": {"status": "rejected"}}}
        self.assertEqual(task_execution_status("coordinate_agents", {"execute": True}, result), "rejected")

    def test_coordinator_plan_reuses_navigation_recommendation(self):
        from orbit_ros.nao.humanoid import HumanoidSession
        from orbit_ros.nao.robot_agents import MultiAgentCoordinator
        session = HumanoidSession(sim="fake", log_dir=False, memory=False)
        session.load_scene("living_room")
        result = MultiAgentCoordinator(session).coordinate("go to kitchen")
        plan_step = result["agents"]["plan"]["recommended_next_step"]
        navigation = result["agents"]["navigation"]
        self.assertEqual(plan_step, navigation)

    def test_task_capture_dispatches_camera_session_tool(self):
        from tools.capture_evidence import execute_task_tool
        from orbit_ros.nao.humanoid import HumanoidSession
        session = HumanoidSession(sim="fake", log_dir=False, memory=False)
        session.load_scene("living_room")
        result = execute_task_tool(session, "camera", {"mode": "follow"})
        self.assertIn(result["status"], ("ok", "error"))


if __name__ == "__main__":
    unittest.main()
