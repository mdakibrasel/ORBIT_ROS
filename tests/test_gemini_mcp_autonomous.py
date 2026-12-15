"""Offline tests for gemini_mcp_autonomous.py: tool allowlist, 503 fallback, failure detection, token logging."""
import json, os, sys, unittest
from types import SimpleNamespace
from unittest import mock
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from google.genai import errors
import gemini_mcp_autonomous as g


def api_error(code):
    return errors.APIError(code, {"error": {"code": code, "message": "high demand", "status": "UNAVAILABLE"}})


class FakeModels:
    def __init__(self, script): self.script, self.calls = list(script), []
    def generate_content(self, model, contents, config):
        self.calls.append((model, config))
        step = self.script.pop(0)
        if isinstance(step, Exception): raise step
        return SimpleNamespace(text=json.dumps(step), usage_metadata=SimpleNamespace(
            prompt_token_count=100, candidates_token_count=20, thoughts_token_count=30))


class GeminiAutonomousTest(unittest.TestCase):
    def setUp(self):
        p = mock.patch.dict(os.environ, {"GEMINI_MODEL": "gemini-3.8-flash"}); p.start(); self.addCleanup(p.stop)

    def test_allowlist_excludes_joint_control_and_box_manipulation(self):
        for bad in ("move_joints", "return_chocolate_box", "transfer_chocolate_box", "dance", "set_no_go_zone"):
            self.assertFalse(g.is_allowed(bad), bad)
        for ok in ("go_to_room", "clean_room", "stop_robot", "get_pose", "verify_cleaning"):
            self.assertTrue(g.is_allowed(ok), ok)
        with self.assertRaises(ValueError):
            g.safety_check({"tool": "move_joints", "arguments": {}}, {"name": "move_joints"})

    def test_out_of_house_coordinates_rejected(self):
        tool = {"name": "go_to", "inputSchema": {"type": "object", "properties": {"x": {"type": "number"}}}}
        with self.assertRaises(ValueError): g.safety_check({"tool": "go_to", "arguments": {"x": 12}}, tool)
        g.safety_check({"tool": "go_to", "arguments": {"x": 4.0}}, tool)

    def test_503_falls_back_to_next_stable_model_and_uses_json_schema(self):
        fake = SimpleNamespace(models=FakeModels([api_error(503), {"actions": [], "message": "ok"}]))
        with mock.patch.object(g, "record_usage"):
            model, plan = g.gemini_json(fake, "p", g.plan_schema(["go_to_room"]))
        self.assertEqual((model, plan["message"]), ("gemini-3.6-flash", "ok"))
        self.assertEqual([c[0] for c in fake.models.calls], ["gemini-3.8-flash", "gemini-3.6-flash"])
        cfg = fake.models.calls[1][1]
        self.assertEqual(cfg.response_mime_type, "application/json")
        self.assertEqual(cfg.response_json_schema["properties"]["actions"]["items"]["properties"]["tool"]["enum"], ["go_to_room"])

    def test_bad_request_is_not_retried_on_other_model(self):
        fake = SimpleNamespace(models=FakeModels([api_error(400)]))
        with self.assertRaises(RuntimeError): g.gemini_json(fake, "p", g.SUMMARY_SCHEMA)
        self.assertEqual(len(fake.models.calls), 1)

    def test_usage_logged_with_thinking_tokens_as_output(self):
        fake = SimpleNamespace(models=FakeModels([{"message": "x"}]))
        with mock.patch("orbit_ros.quota.record") as rec:
            g.gemini_json(fake, "p", g.SUMMARY_SCHEMA)
        args = rec.call_args.args
        self.assertEqual(args[:5], ("gemini", "gemini-3.8-flash", 100, 50, 150))

    def test_tool_failed_reads_iserror_and_status_not_null_error_field(self):
        ok = {"content": [{"type": "text", "text": json.dumps({"status": "ok", "error": None})}], "isError": False}
        self.assertFalse(g.tool_failed(ok))
        self.assertTrue(g.tool_failed({"content": [], "isError": True}))
        self.assertTrue(g.tool_failed({"content": [{"type": "text", "text": json.dumps({"success": False})}]}))

    def test_arguments_json_parsed_and_bad_json_rejected(self):
        self.assertEqual(g.action_arguments({"tool": "go_to_room", "arguments_json": '{"room": "kitchen"}'}), {"room": "kitchen"})
        self.assertEqual(g.action_arguments({"tool": "get_pose", "arguments_json": ""}), {})
        with self.assertRaises(RuntimeError): g.action_arguments({"tool": "go_to", "arguments_json": "{x: 1"})
        with self.assertRaises(RuntimeError): g.action_arguments({"tool": "go_to", "arguments_json": "[1]"})

    def test_retry_options_follow_google_guidance(self):
        self.assertIn(503, g.RETRY.http_status_codes); self.assertIn(429, g.RETRY.http_status_codes)
        self.assertNotIn(400, g.RETRY.http_status_codes)


if __name__ == "__main__":
    unittest.main()
