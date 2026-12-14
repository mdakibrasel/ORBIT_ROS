"""API key failover (orbit_ros/keyring.py) through the real clients, against a local stand-in for an OpenAI-compatible
provider that answers per key: rejected key, daily quota (Groq's 429 text, with an organization), per-minute limit, success."""
import http.server, json, logging, os, tempfile, threading, time, unittest
from unittest import mock

from orbit_ros import keyring, monitor, quota

DAILY = ("Rate limit reached for model `m` in organization `org_{org}` service tier `on_demand` on tokens per day (TPD): "
         "Limit 200000, Used 199000, Requested 3000. Please try again in 7m12.5s.")
MINUTE = ("Rate limit reached for model `m` in organization `org_{org}` service tier `on_demand` on tokens per minute (TPM): "
          "Limit 8000, Used 7900, Requested 900. Please try again in 1.2s.")


class _Provider(http.server.BaseHTTPRequestHandler):
    seen = []

    def log_message(self, *a): pass

    def do_POST(self):
        self.rfile.read(int(self.headers.get("Content-Length") or 0))
        key = self.headers.get("Authorization", "").split()[-1]
        _Provider.seen.append(key)
        kind, _, org = key.partition(":")
        if kind == "bad":
            return self._send(401, {"error": {"message": "Invalid API Key"}})
        if kind == "daily":
            return self._send(429, {"error": {"message": DAILY.format(org=org)}})
        if kind == "minute":
            return self._send(429, {"error": {"message": MINUTE.format(org=org)}}, {"retry-after": "1"})
        if kind == "down":
            return self._send(503, {"error": {"message": "service unavailable"}})
        reply = {"choices": [{"message": {"role": "assistant", "content": '{"ok": true}'}, "finish_reason": "stop"}],
                 "usage": {"prompt_tokens": 11, "completion_tokens": 3, "total_tokens": 14}}
        self._send(200, reply, {"x-ratelimit-limit-requests": "1000", "x-ratelimit-remaining-requests": "990"})

    def _send(self, code, body, headers=None):
        data = json.dumps(body).encode()
        self.send_response(code)
        for k, v in (headers or {}).items(): self.send_header(k, v)
        self.send_header("Content-Type", "application/json"); self.send_header("Content-Length", str(len(data)))
        self.end_headers(); self.wfile.write(data)


class FailoverTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.srv = http.server.ThreadingHTTPServer(("127.0.0.1", 0), _Provider)
        threading.Thread(target=cls.srv.serve_forever, daemon=True).start()
        cls.base = f"http://127.0.0.1:{cls.srv.server_address[1]}"

    @classmethod
    def tearDownClass(cls):
        cls.srv.shutdown()

    def setUp(self):
        _Provider.seen = []
        self.tmp = tempfile.TemporaryDirectory()
        self.patches = [mock.patch.object(quota, "DB_PATH", os.path.join(self.tmp.name, "usage.db")),
                        mock.patch.dict(os.environ, {"GROQ_BASE_URL": self.base, "LLM_MIN_INTERVAL": "0"})]
        for p in self.patches: p.start()
        for n in ["GROQ_API_KEY"] + [f"GROQ_API_KEY_{i}" for i in range(2, 10)]: os.environ.pop(n, None)
        self.lines = []
        h = logging.Handler(); h.emit = lambda r: self.lines.append(r.getMessage())
        self.h = h; lg = logging.getLogger(monitor.LOGGER); lg.addHandler(h)
        self.level = lg.level; lg.setLevel(logging.DEBUG)

    def tearDown(self):
        lg = logging.getLogger(monitor.LOGGER); lg.removeHandler(self.h); lg.setLevel(self.level)
        for p in reversed(self.patches): p.stop()
        self.tmp.cleanup()

    def keys(self, *values):
        for i, v in enumerate(values):
            os.environ["GROQ_API_KEY" + ("" if i == 0 else f"_{i + 1}")] = v

    def assertNoKeyLeak(self, *values):
        text = "\n".join(self.lines) + open(quota.DB_PATH, "rb").read().decode("latin-1")
        for v in values: self.assertNotIn(v, text)

    def test_planner_client_moves_past_a_rejected_key_and_an_exhausted_key(self):
        from orbit_ros.llm import OpenAICompatClient
        self.keys("bad:x", "daily:A", "good:B")
        c = OpenAICompatClient("groq", "m", max_retries=2, min_interval=0)
        self.assertEqual(c.complete("hi"), '{"ok": true}')
        self.assertEqual(c.key_id, "groq#3")
        self.assertEqual(_Provider.seen, ["bad:x", "daily:A", "good:B"])          # each key once, no waiting
        self.assertTrue(any("KEY CHANGE groq#1 -> groq#2" in l for l in self.lines))
        self.assertTrue(any("KEY CHANGE groq#2 -> groq#3" in l for l in self.lines))
        st = {s["id"]: s for s in c.keys.status()}
        self.assertEqual(st["groq#1"]["state"], "rejected")
        self.assertTrue(st["groq#2"]["state"].startswith("resting 7 min"))        # the provider's own reset time
        # usage and the provider-reported limits are stored per key
        self.assertTrue(any(l.startswith("groq/m key groq#3") for l in quota.status_lines("groq", "m")))
        self.assertTrue(any("tokens/day" in l for l in quota.status_lines("groq", "m", "groq#2")))
        self.assertNoKeyLeak("bad:x", "daily:A", "good:B")

    def test_daily_quota_blocks_every_key_of_the_same_account(self):
        ring = keyring.KeyRing("groq", "GROQ_API_KEY", keys=["k1", "k2", "k3"])
        a, b, c = ring.slots
        b["account"] = quota.classify_error(429, DAILY.format(org="A"))["account"]      # learnt from an earlier reply
        d = ring.report(a, quota.classify_error(429, DAILY.format(org="A")))
        self.assertEqual(d["action"], "switch"); self.assertIs(d["to"], c)                # k2 shares the account: skipped
        self.assertGreater(b["until"], time.time() + 400)

    def test_per_minute_limit_rests_the_key_briefly_and_all_keys_out_fails_with_the_reset(self):
        ring = keyring.KeyRing("groq", "GROQ_API_KEY", keys=["k1", "k2"], max_wait_s=5)
        d = ring.report(ring.slots[0], quota.classify_error(429, MINUTE.format(org="A")))
        self.assertEqual(d["action"], "switch")
        d = ring.report(ring.slots[1], quota.classify_error(429, DAILY.format(org="B")))
        self.assertEqual(d["action"], "wait"); self.assertLessEqual(d["wait_s"], 1.3)  # k1 back within its 1.2 s
        ring2 = keyring.KeyRing("groq", "GROQ_API_KEY", keys=["k1"])
        d = ring2.report(ring2.slots[0], quota.classify_error(429, DAILY.format(org="A")))
        self.assertEqual(d["action"], "fail"); self.assertIn("available again in 7 min", d["error"])

    def test_chat_client_fails_over_and_logs_the_key(self):
        import orbit_chat
        self.keys("daily:A", "minute:B", "good:C")
        m = orbit_chat.ChatModel("groq", "m", base_url=self.base, max_retries=2)
        msg = m.ask([{"role": "user", "content": "hi"}], [])
        self.assertEqual(msg["content"], '{"ok": true}')
        self.assertEqual(m.key_id, "groq#3")
        self.assertEqual(m.usage["calls"], 1)
        self.assertTrue(any("[groq#3]" in l for l in self.lines))
        self.assertNoKeyLeak("daily:A", "minute:B", "good:C")

    def test_metatool_client_fails_over(self):
        from orbit_ros.metatool.llm_io import LlmClient
        self.keys("down:A", "bad:B", "good:C")
        c = LlmClient("groq", "m", max_retries=1)
        out = c._post({"model": "m", "messages": []})
        self.assertEqual(out["usage"]["total_tokens"], 14)
        self.assertEqual(c.key_id, "groq#3")
        self.assertNoKeyLeak("down:A", "bad:B", "good:C")

    def test_single_key_behaves_as_before(self):
        from orbit_ros.llm import OpenAICompatClient
        self.keys("good:A")
        c = OpenAICompatClient("groq", "m", max_retries=0, min_interval=0)
        self.assertEqual(c.complete("hi"), '{"ok": true}')
        self.assertFalse(any("KEY CHANGE" in l for l in self.lines))

    def test_status_lists_only_configured_keys_and_alarm_names_the_other_keys(self):
        from orbit_ros.llm import OpenAICompatClient
        self.keys("good:A", "good:B")
        c = OpenAICompatClient("groq", "m", max_retries=0, min_interval=0)
        c.complete("hi")
        quota.record_error("groq", "m", 401, "Invalid API Key", key_id="groq#old")         # a key no longer configured
        shown = "\n".join(quota.status_lines("groq", "m", keys=["groq#1", "groq#2"]))
        self.assertIn("key groq#1", shown); self.assertNotIn("groq#old", shown)
        quota._warned.clear()
        quota.record_error("groq", "m", 429, DAILY.format(org="A"), key_id="groq#1", retrying=True)
        alarm = [l for l in self.lines if l.startswith("QUOTA groq/m key groq#1")]
        self.assertTrue(alarm and "other configured keys: groq#2" in alarm[-1], self.lines)

    def test_planner_calls_and_key_changes_are_counted_in_the_run_summary(self):
        from orbit_ros.llm import OpenAICompatClient
        self.keys("bad:x", "good:B")
        before = dict(monitor.stats.counts)
        OpenAICompatClient("groq", "m", max_retries=1, min_interval=0).complete("hi")
        self.assertEqual(monitor.stats.counts.get("llm_calls", 0) - before.get("llm_calls", 0), 1)
        self.assertEqual(monitor.stats.counts.get("key_switches", 0) - before.get("key_switches", 0), 1)
        self.assertTrue(any("key_switches=" in l for l in monitor.summary_lines()))

    def test_duplicate_keys_count_once(self):
        ring = keyring.KeyRing("groq", "GROQ_API_KEY", keys=["k1", "k1", "", "k2"])
        self.assertEqual([s["id"] for s in ring.slots], ["groq#1", "groq#2"])


if __name__ == "__main__":
    unittest.main()
