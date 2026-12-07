"""Offline unit tests of the conversation pipeline's own logic (tag parsing, script fallback, history, plan-mode routing).
They do not count as language-recognition evidence: that is tested live with the real model, microphone and Webots."""
import unittest

from orbit_ros.nao import conversation as cv


class TestLanguageTags(unittest.TestCase):
    def test_tag_is_stripped_and_returned(self):
        self.assertEqual(cv.split_language_tag("[lang=bn] আমি রান্নাঘরে যাচ্ছি"), ("আমি রান্নাঘরে যাচ্ছি", "bn"))
        self.assertEqual(cv.split_language_tag("[LANG = pt-BR] Indo"), ("Indo", "pt"))

    def test_missing_tag_falls_back_to_script_then_default(self):
        self.assertEqual(cv.split_language_tag("Привет")[1], "ru")
        self.assertEqual(cv.split_language_tag("hello", fallback="tr")[1], "tr")

    def test_script_language(self):
        self.assertEqual(cv.script_language("রান্নাঘরে যাও"), "bn")
        self.assertEqual(cv.script_language("キッチンへ行って"), "ja")
        self.assertEqual(cv.script_language("go to table 3 এবং ফিরে এসো"), "bn")
        self.assertIsNone(cv.script_language("gehe zur Küche"))

    def test_whisper_names_map_to_codes(self):
        self.assertEqual(cv.whisper_code("Bengali"), "bn")
        self.assertEqual(cv.whisper_code("hu"), "hu")
        self.assertIsNone(cv.whisper_code("klingon"))


class _Model:
    def __init__(self, replies): self.replies, self.seen = list(replies), []
    def ask(self, messages, tools):
        self.seen.append([dict(m) for m in messages]); return {"content": self.replies.pop(0)}


class TestConversationFlow(unittest.TestCase):
    def test_history_is_trimmed_by_whole_user_turns(self):
        c = cv.Conversation(_Model([]), None, [], history_turns=2)
        for k in range(5):
            c.messages += [{"role": "user", "content": str(k)}, {"role": "assistant", "content": "ok"}]
        c._trim()
        self.assertEqual([m["content"] for m in c.messages if m["role"] == "user"], ["3", "4"])
        self.assertEqual(c.messages[0]["role"], "system")

    def test_plan_mode_asks_instead_of_acting_when_ambiguous(self):
        model = _Model(['{"language": "de", "reply": "Welche Box meinst du?"}'])
        c = cv.Conversation(model, None, [], mode="plan")
        self.assertEqual(c.handle("bring die Box"), ("Welche Box meinst du?", "de"))

    def test_speech_carries_the_recognised_language(self):
        model = _Model(['{"language": "tr", "reply": "Hangi masa?"}'])
        c = cv.Conversation(model, None, [], mode="plan")
        c.handle("masaya git", source="speech", heard_language="turkish")
        self.assertIn("[speech, recognised language: tr]", model.seen[0][-2]["content"])

    def test_rules_separate_talk_from_action(self):
        self.assertIn("Talking is not acting", cv.CONVERSATION_RULES)
        self.assertIn("Never describe observations", cv.CONVERSATION_RULES)


if __name__ == "__main__":
    unittest.main()


class TestToolSelection(unittest.TestCase):
    def _tools(self, names):
        return [{"type": "function", "function": {"name": n, "description": f"{n} does things. More text here.", "parameters": {}}}
                for n in names]

    def test_only_selected_tools_and_the_core_are_sent(self):
        names = ["get_pose", "stop_robot"] + [f"tool_{k}" for k in range(20)] + ["go_to_room"]
        model = _Model(['{"tools": ["go_to_room", "unknown_tool"]}'])
        c = cv.Conversation(model, None, self._tools(names))
        chosen = c._tools_for("Mutfağa git")
        self.assertEqual([t["function"]["name"] for t in chosen], ["get_pose", "stop_robot", "go_to_room"])
        self.assertIn("go_to_room: go_to_room does things.", model.seen[0][0]["content"])

    def test_old_tool_results_are_shortened(self):
        c = cv.Conversation(_Model([]), None, [])
        c.messages += [{"role": "user", "content": "a"}, {"role": "tool", "content": "x" * 5000},
                       {"role": "assistant", "content": "ok"}, {"role": "user", "content": "b"}, {"role": "tool", "content": "y" * 5000}]
        c._trim()
        self.assertLess(len(c.messages[2]["content"]), 400)
        self.assertEqual(len(c.messages[5]["content"]), 5000)


class TestAutoRouting(unittest.TestCase):
    """mode='auto': talk -> reply; question -> read-only tools only; physical task -> the plan-conditioned meta-tool loop."""

    def _tools(self, names):
        return [{"type": "function", "function": {"name": n, "description": f"{n}.", "parameters": {}}} for n in names]

    def test_question_gets_only_read_only_tools(self):
        from unittest import mock
        names = ["get_pose", "stop_robot", "object_locations", "go_to_room", "transfer_chocolate_box"]
        model = _Model(['{"language": "en", "question": "which table has the red box?"}'])
        c = cv.Conversation(model, None, self._tools(names), mode="auto", select_tools=False)
        seen = {}
        with mock.patch("orbit_chat.run_turn", lambda m, mcp, msgs, tools, content, **k: seen.setdefault("tools", [t["function"]["name"] for t in tools]) and "[lang=en] On table 1."):
            answer, lang = c.handle("which table has the red box?")
        self.assertEqual(c.last_route, "question")
        self.assertNotIn("go_to_room", seen["tools"]); self.assertNotIn("transfer_chocolate_box", seen["tools"])
        self.assertIn("object_locations", seen["tools"])
        self.assertEqual(lang, "en")

    def test_physical_task_goes_to_the_planner(self):
        from unittest import mock
        model = _Model(['{"language": "tr", "instruction": "go to the kitchen"}', "[lang=tr] Mutfaktayım."])
        c = cv.Conversation(model, None, [], mode="auto")
        with mock.patch("orbit_chat.plan_turn", lambda mcp, text: f"done: {text}") as _:
            answer, lang = c.handle("Mutfağa git")
        self.assertEqual(c.last_route, "instruction")
        self.assertEqual(lang, "tr")
        self.assertTrue(any("done: go to the kitchen" in str(m.get("content")) for m in c.messages))

    def test_small_talk_is_answered_without_tools(self):
        model = _Model(['{"language": "hu", "reply": "Jól vagyok, köszönöm!"}'])
        c = cv.Conversation(model, None, [], mode="auto")
        answer, lang = c.handle("Hogy vagy?")
        self.assertEqual(c.last_route, "reply"); self.assertEqual(lang, "hu"); self.assertIn("Jól vagyok", answer)
