"""Code checks for the live harness (NO robot, NO LLM). Live behavior is covered by @pytest.mark.live tests that run under Webots."""
import csv, json, os, tempfile, unittest
from unittest import mock
from tools.live import all_commands_live as commands
from tools.live import webots_session as ws


class TestAllCommandsEvidence(unittest.TestCase):
    def test_async_cancellation_requires_a_terminal_task_state(self):
        success = {"ok_call": True, "is_error": False, "payload": {"status": "cancel_requested"}}
        failed_poll = {"ok_call": False, "is_error": True, "error": "connection lost"}
        with mock.patch.object(commands, "call", side_effect=[success, failed_poll]), \
                mock.patch.object(commands, "record") as record:
            with self.assertRaisesRegex(RuntimeError, "task state is unknown"):
                commands.cancel_and_wait(object(), "task-1")
        self.assertEqual([entry.args[0] for entry in record.call_args_list],
                         ["cancel_task", "get_task_status"])

    def test_async_cancellation_accepts_confirmed_terminal_state(self):
        success = {"ok_call": True, "is_error": False, "payload": {"status": "cancel_requested"}}
        finished = {"ok_call": True, "is_error": False, "payload": {"status": "cancelled"}}
        with mock.patch.object(commands, "call", side_effect=[success, finished]), \
                mock.patch.object(commands, "record"):
            commands.cancel_and_wait(object(), "task-1")

    def test_motion_verification_distinguishes_fallback_from_motor_movement(self):
        start = {"x": 1.0, "y": 2.0}
        end = {"x": 1.1, "y": 2.0}
        ok = {"ok_call": True, "is_error": False, "payload": {"status": "ok"}}
        actual = commands._verify_walk(start, end, ok, 3, 3)
        self.assertFalse(actual["is_error"])
        self.assertEqual(actual["payload"]["status"], "motion_without_fallback")
        fallback = commands._verify_walk(start, end, ok, 3, 4)
        self.assertTrue(fallback["is_error"])
        self.assertEqual(fallback["payload"]["status"], "fallback_used")
        self.assertEqual(commands._verify_walk(start, start, ok, 3, 3)["payload"]["status"], "no_progress")
        self.assertEqual(commands._verify_walk(start, end, ok, None, 3)["payload"]["status"], "unverified")
        self.assertEqual(commands._verify_walk({}, end, ok, 3, 3)["payload"]["status"], "unverified")
        self.assertEqual(commands._verify_walk(start, end, ok, 4, 3)["payload"]["status"], "unverified")
        veto = {"ok_call": True, "is_error": True, "payload": {"status": "vetoed"}}
        guarded = commands._verify_walk(start, start, veto, 3, 3)
        self.assertFalse(guarded["is_error"])
        self.assertEqual(guarded["payload"]["status"], "guarded")
        self.assertEqual(commands._verify_walk(start, end, veto, 3, 3)["payload"]["status"], "unverified")

    def test_stop_verification_requires_the_stop_latch_to_reject_motion(self):
        stop = {"ok_call": True, "is_error": False, "payload": {"status": "ok"}}
        refused = {"ok_call": True, "is_error": True,
                   "payload": {"status": "rejected", "message": "robot is stopped (load_scene restarts it)"}}
        self.assertTrue(commands._stopped_motion_refused(stop, refused))
        self.assertFalse(commands._stopped_motion_refused(stop, {
            "ok_call": True, "is_error": True, "payload": {"status": "error", "message": "connection lost"}}))
        self.assertFalse(commands._stopped_motion_refused(
            {"ok_call": False, "is_error": True, "payload": None}, refused))

    def test_failed_calls_are_not_counted_as_successful(self):
        with tempfile.TemporaryDirectory() as directory:
            with mock.patch.object(commands, "OUT", directory), \
                    mock.patch.object(commands, "RESULTS", []), \
                    open(os.path.join(directory, "trace.jsonl"), "w", encoding="utf-8") as trace, \
                    mock.patch.object(commands, "_trace", trace):
                commands.record("resume_task", "valid", {}, {
                    "ok_call": True, "is_error": True, "payload": {"status": "rejected"}})
                commands.record("wait_for_object", "valid", {}, {
                    "ok_call": True, "is_error": False, "payload": {"status": "ok"}})
                commands.record("walk_forward", "verify", {}, {
                    "ok_call": True, "is_error": True, "payload": {"status": "fallback_used"}})
                commands._finish()
                with open(os.path.join(directory, "results.json"), encoding="utf-8") as stream:
                    summary = json.load(stream)["summary"]
        self.assertEqual(summary["commands_tested"], 3)
        self.assertEqual(summary["commands_with_successful_valid_call"], 1)
        self.assertEqual(summary["failed_verify_checks"], ["walk_forward"])
        self.assertIn("resume_task", summary["without_successful_valid_call"])
        self.assertNotIn("wait_for_object", summary["without_successful_valid_call"])


class TestEvidencePackWriter(unittest.TestCase):
    def test_synthetic_pack_has_all_files(self):
        old = ws.RESULTS
        try:
            ws.RESULTS = tempfile.mkdtemp()
            poses = [(0.0, 4.8, 3.1, 180.0, 0), (0.5, 4.6, 3.1, 180.0, 0), (1.0, 4.4, 3.1, 180.0, 0)]
            d = ws._synthetic_pack("run1", "trialA", poses)
            for name in ("trace.jsonl", "true_poses.csv", "plan.json", "metrics.json", "verdict.json", "webots_console.txt"):
                self.assertTrue(os.path.exists(os.path.join(d, name)), name)
            rows = list(csv.reader(open(os.path.join(d, "true_poses.csv"), encoding="utf-8")))
            self.assertEqual(rows[0], ["t", "x", "y", "yaw", "fallen"])
            self.assertEqual(len(rows), 4)
        finally:
            ws.RESULTS = old

    def test_motion_count(self):
        self.assertEqual(ws._count_motion([(0, 0, 0, 0, 0), (1, 0.2, 0, 0, 0), (2, 0.2, 0.1, 0, 0)]), 0.3)
        self.assertEqual(ws._count_motion([(0, 1, 1, 0, 0)]), 0.0)   # a single sample = no observed motion

    def test_port_listening_is_false_on_a_dead_port(self):
        self.assertFalse(ws.port_listening(port=59999))


if __name__ == "__main__":
    unittest.main()
