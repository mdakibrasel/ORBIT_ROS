"""Offline tests for groq_mcp_autonomous.py deterministic routing and gemini_mcp_readonly.py 503 fallback."""
import os, sys, unittest
from types import SimpleNamespace
from unittest import mock
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from google.genai import errors
import groq_mcp_autonomous as gq
import gemini_mcp_readonly as gr

TOOLS = [
    {"name": "turn", "inputSchema": {"type": "object", "properties": {"direction": {"enum": ["left", "right"], "type": "string"},
                                                                      "degrees": {"enum": [40, 60, 180], "type": "integer"}},
                                     "required": ["direction", "degrees"]}},
    {"name": "go_to_room", "inputSchema": {"type": "object", "properties": {"room": {"enum": ["living_room", "kitchen", "bedroom", "bathroom"],
                                                                                    "type": "string"}}, "required": ["room"]}},
    {"name": "return_to_start", "inputSchema": {"type": "object", "properties": {}}},
]


class GroqRoutingTest(unittest.TestCase):
    def test_return_is_not_a_turn(self):
        self.assertEqual(gq.choose_tool("return to the start", TOOLS), (None, None))   # left to the LLM

    def test_turn_and_angle_are_whole_words(self):
        tool, args = gq.choose_tool("turn left 60 degrees", TOOLS)
        self.assertEqual((tool["name"], args), ("turn", {"direction": "left", "degrees": 60}))
        self.assertEqual(gq.choose_tool("rotate right", TOOLS)[1], {"direction": "right", "degrees": 40})
        self.assertEqual(gq.choose_tool("turn right 1600", TOOLS)[1]["degrees"], 40)    # 1600 is not 60

    def test_room_navigation(self):
        self.assertEqual(gq.choose_tool("go to the living room", TOOLS)[1], {"room": "living_room"})

    def test_usage_logged(self):
        r = SimpleNamespace(usage=SimpleNamespace(prompt_tokens=10, completion_tokens=5, total_tokens=15))
        with mock.patch("orbit_ros.quota.record") as rec:
            gq.record_usage(r, 0.5)
        self.assertEqual(rec.call_args.args[:5], ("groq", gq.MODEL, 10, 5, 15))


class GeminiReadonlyFallbackTest(unittest.TestCase):
    def test_503_falls_back_to_next_model(self):
        calls = []
        def gen(model, contents):
            calls.append(model)
            if len(calls) == 1:
                raise errors.APIError(503, {"error": {"code": 503, "message": "high demand", "status": "UNAVAILABLE"}})
            return SimpleNamespace(text="summary", usage_metadata=None)
        fake = SimpleNamespace(models=SimpleNamespace(generate_content=gen))
        self.assertEqual(gr.generate_summary(fake, "x"), "summary")
        self.assertEqual(calls, gr.MODEL_CANDIDATES[:2])


if __name__ == "__main__":
    unittest.main()
