"""Offline tests for tools/multilingual_eval.py scoring (no LLM, no Webots)."""
import os, sqlite3, sys, tempfile, unittest
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "tools"))
import multilingual_eval as me


class MultilingualScoringTest(unittest.TestCase):
    def test_every_language_has_all_five_commands(self):
        for lang in ("hu", "tr", "zh", "fr", "bn", "en"):
            self.assertIn(lang, me.COMMANDS)
        for lang, cmds in me.COMMANDS.items():
            self.assertEqual(len(cmds), len(me.EXPECT), lang)
            self.assertTrue(all(c.strip() for c in cmds), lang)

    def test_ordered_match_with_exact_args_and_extra_steps_allowed(self):
        exp = me.EXPECT["C4"]
        steps = [{"tool": "get_pose", "args": {}}, {"tool": "go_to_room", "args": {"room": "bathroom"}},
                 {"tool": "turn", "args": {"direction": "right", "degrees": 40}}]
        self.assertTrue(me.match(steps, exp))
        self.assertFalse(me.match(list(reversed(steps)), exp))                          # wrong order
        self.assertFalse(me.match([steps[1], {"tool": "turn", "args": {"direction": "right", "degrees": 60}}], exp))

    def test_classify_outcomes(self):
        ok = {"status": "ok", "ready": True, "plan": {"steps": [{"tool": "go_to_room", "args": {"room": "kitchen"}}]}}
        self.assertEqual(me.classify(ok, me.EXPECT["C1"])[0], "correct")
        wrong = {"status": "ok", "ready": True, "plan": {"steps": [{"tool": "go_to_room", "args": {"room": "bedroom"}}]}}
        self.assertEqual(me.classify(wrong, me.EXPECT["C1"])[0], "wrong_plan")
        clean = {"status": "ok", "ready": False, "preview_status": "incomplete",
                 "steps": [{"tool": "clean_room", "status": "unmodeled"}],
                 "plan": {"steps": [{"tool": "go_to_room", "args": {"room": "bedroom"}},
                                    {"tool": "clean_room", "args": {"room": "bedroom", "mode": "vacuum"}}]}}
        self.assertEqual(me.classify(clean, me.EXPECT["C3"])[0], "correct")       # cleaning motion is not route-modelled
        blocked = dict(clean, preview_status="blocked", steps=[{"tool": "go_to_room", "status": "blocked"}])
        self.assertEqual(me.classify(blocked, me.EXPECT["C3"])[0], "wrong_plan")
        self.assertEqual(me.classify({"status": "error", "message": "HTTP Error 503: Service Unavailable"}, me.EXPECT["C1"])[0], "unavailable")
        self.assertEqual(me.classify({"status": "refused", "message": "not a robot task"}, me.EXPECT["C1"])[0], "refused")


class UsageCountTest(unittest.TestCase):
    def test_consecutive_commands_never_share_a_request_and_other_providers_are_left_out(self):
        db = os.path.join(tempfile.mkdtemp(), "u.db")
        self.assertEqual(me.last_request_id(db), 0)
        c = sqlite3.connect(db)
        c.execute("create table requests(id integer primary key, t real, provider text, model text, prompt_tokens integer, "
                  "completion_tokens integer, status text)")
        add = lambda t, prov, tok: (c.execute("insert into requests(t,provider,model,prompt_tokens,completion_tokens,status) "
                                              "values(?,?,'m',?,1,'ok')", (t, prov, tok)), c.commit())
        add(99.0, "groq", 7)
        counted = []
        for t, tok in ((100.0, 10), (100.2, 20)):                    # two commands answered 0.2 s apart
            seen = me.last_request_id(db)
            add(t, "groq", tok); add(t, "gemini", 1000)
            counted.append(sum(r[2] for r in me.usage_since(db, seen, "groq")))
        c.close()
        self.assertEqual(counted, [10, 20])


if __name__ == "__main__":
    unittest.main()
