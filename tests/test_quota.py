"""LLM usage and quota tracking (orbit_ros/quota.py), without a provider. The 429 text below is the one Groq returned in the
cost-trial retry of 2026-12-05 (results_experiments/cost_20261205_completion_retry1/trials.jsonl)."""
import json, logging, os, tempfile, time, unittest
from unittest import mock

from orbit_ros import monitor, quota

GROQ_429 = ('{"error":{"message":"Rate limit reached for model `openai/gpt-oss-120b` in organization `org_x` service tier '
            '`on_demand` on tokens per day (TPD): Limit 200000, Used 198357, Requested 2078. Please try again in 3m7.92s. '
            'Need more tokens? Upgrade to Dev Tier today"}}')
GROQ_HEADERS = {"x-ratelimit-limit-requests": "1000", "x-ratelimit-remaining-requests": "640", "x-ratelimit-reset-requests": "8h38m24s",
                "x-ratelimit-limit-tokens": "8000", "x-ratelimit-remaining-tokens": "5200", "x-ratelimit-reset-tokens": "21s"}
P, M = "groq", "openai/gpt-oss-120b"


class _Base(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.patches = [mock.patch.object(quota, "DB_PATH", os.path.join(self.tmp.name, "usage.db")),
                        mock.patch.dict(os.environ, {}, clear=False)]
        for p in self.patches: p.start()
        for k in ("ORBIT_TRIAL_ID", "ORBIT_TASK_ID", "ORBIT_EXPERIMENT", "ORBIT_QUOTA_LIMITS", "ORBIT_LLM_FALLBACKS",
                  "ORBIT_PROVIDER_SWITCH", "ORBIT_QUOTA_WARN"):
            os.environ.pop(k, None)
        quota._warned.clear()
        self.logs = []
        handler = logging.Handler(); handler.emit = lambda r: self.logs.append((r.levelname, r.getMessage()))
        self.handler = handler; logging.getLogger(monitor.LOGGER).addHandler(handler)

    def tearDown(self):
        logging.getLogger(monitor.LOGGER).removeHandler(self.handler)
        for p in reversed(self.patches): p.stop()
        self.tmp.cleanup()


class ParseTest(_Base):
    def test_durations(self):
        for text, s in (("2m59.56s", 179.56), ("7.66s", 7.66), ("8h38m24s", 31104), ("120ms", 0.12), ("30", 30.0)):
            self.assertAlmostEqual(quota.parse_duration(text), s, places=2)
        self.assertIsNone(quota.parse_duration("soon")); self.assertIsNone(quota.parse_duration(None))

    def test_groq_headers_name_their_windows(self):
        w = {(l["unit"], l["window"]): l for l in quota.limits_from_headers("groq", GROQ_HEADERS)}
        self.assertEqual(w[("requests", "day")]["remaining"], 640)
        self.assertEqual(w[("tokens", "minute")]["used"], 2800)
        self.assertAlmostEqual(w[("tokens", "minute")]["reset_at"] - time.time(), 21, delta=2)

    def test_unknown_provider_window_is_not_guessed(self):
        w = quota.limits_from_headers("someprovider", {"x-ratelimit-limit-tokens": "10", "x-ratelimit-remaining-tokens": "5"})
        self.assertEqual(w[0]["window"], "unknown")

    def test_explicit_window_headers(self):
        h = {"x-ratelimit-limit-tokens-day": "1000000", "x-ratelimit-remaining-tokens-day": "250000", "x-ratelimit-reset-tokens-day": "3600"}
        w = quota.limits_from_headers("cerebras", h)[0]
        self.assertEqual((w["window"], w["used"]), ("day", 750000))

    def test_real_groq_daily_429(self):
        info = quota.classify_error(429, GROQ_429, {"retry-after": "188"})
        self.assertEqual(info["kind"], "daily quota exhausted")
        self.assertEqual((info["limit"]["limit"], info["limit"]["used"], info["limit"]["requested"]), (200000, 198357, 2078))
        self.assertAlmostEqual(info["retry_in_s"], 187.92, places=2)
        self.assertIn("limit 200000, used 198357, this request needs 2078", info["reason"])

    def test_other_errors(self):
        self.assertEqual(quota.classify_error(429, "slow down")["kind"], "rate limited")
        self.assertEqual(quota.classify_error(503, "")["kind"], "temporary provider error")
        self.assertEqual(quota.classify_error(401, "")["kind"], "authentication error")
        self.assertEqual(quota.classify_error(None, "timed out")["kind"], "network error")
        per_min = quota.classify_error(429, "on tokens per minute (TPM): Limit 8000, Used 7900, Requested 500. Please try again in 1.5s")
        self.assertEqual(per_min["kind"], "rate limit (per minute)")


class RecordTest(_Base):
    def test_unavailable_without_provider_data(self):
        quota.record(P, M, 100, 20, 120, 0.5)
        snap = quota.snapshot(P, M)
        self.assertFalse(snap["available"])
        self.assertEqual(snap["local"]["last_24h"]["tokens"], 120)
        self.assertIn(quota.UNAVAILABLE, "\n".join(quota.status_lines(P, M)))
        self.assertEqual(quota.short_status(P, M), quota.UNAVAILABLE)

    def test_headers_are_stored_and_survive_a_restart(self):
        quota.record(P, M, 100, 20, 120, 0.5, GROQ_HEADERS)
        quota._warned.clear()                                     # a new process: only the store remains
        snap = quota.snapshot(P, M)
        self.assertTrue(snap["available"])
        self.assertEqual({(w["unit"], w["window"]) for w in snap["windows"]}, {("requests", "day"), ("tokens", "minute")})
        self.assertIn("left", quota.short_status(P, M))

    def test_thresholds_warn_once_per_level_and_ignore_minute_windows(self):
        h = dict(GROQ_HEADERS, **{"x-ratelimit-remaining-requests": "290"})      # 71 % of the daily requests used
        quota.record(P, M, 1, 1, 2, 0.1, h); quota.record(P, M, 1, 1, 2, 0.1, h)
        warns = [m for lvl, m in self.logs if "QUOTA" in m]
        self.assertEqual(len(warns), 1); self.assertIn("at 71% (>= 70%)", warns[0])
        quota.record(P, M, 1, 1, 2, 0.1, dict(h, **{"x-ratelimit-remaining-requests": "40"}))
        last = [(lvl, m) for lvl, m in self.logs if "QUOTA" in m][-1]
        self.assertEqual(last[0], "ERROR"); self.assertIn(">= 95%", last[1])
        self.assertFalse(any("per minute" in m for _, m in self.logs if "QUOTA" in m))

    def test_custom_thresholds(self):
        os.environ["ORBIT_QUOTA_WARN"] = "50,99"
        self.assertEqual(quota.thresholds(), [50.0, 99.0])

    def test_daily_429_is_recorded_with_reason_and_counts_towards_the_window(self):
        info = quota.record_error(P, M, 429, GROQ_429, retrying=True)
        self.assertEqual(info["kind"], "daily quota exhausted")
        w = next(w for w in quota.snapshot(P, M)["windows"] if w["window"] == "day")
        self.assertEqual((w["limit"], w["remaining"], w["source"]), (200000, 1643, "HTTP 429 reply"))
        msgs = [m for _, m in self.logs]
        self.assertTrue(any("daily quota exhausted" in m and "recovery: retrying" in m for m in msgs))
        self.assertTrue(any("QUOTA" in m and "99%" in m for m in msgs))

    def test_stale_window_is_dropped(self):
        quota.record_error(P, M, 429, GROQ_429.replace("3m7.92s", "0.01s"))
        time.sleep(0.05)
        self.assertFalse(any(w["window"] == "day" for w in quota.snapshot(P, M)["windows"]))

    def test_configured_limit_is_labelled_and_uses_the_local_count(self):
        os.environ["ORBIT_QUOTA_LIMITS"] = f"{P}:{M}:tokens/day=1000"
        quota.record(P, M, 300, 100, 400, 0.2)
        w = quota.snapshot(P, M)["windows"][0]
        self.assertEqual((w["remaining"], w["pct"]), (600, 40.0))
        self.assertIn("configured limit", w["source"])

    def test_attribution_per_trial_task_and_operation_and_estimate(self):
        quota.record(P, M, 1, 1, 2, 0.1, GROQ_HEADERS)
        with quota.attribute(trial="2/T2_kitchen/auto"):
            self.assertEqual(os.environ["ORBIT_TRIAL_ID"], "2/T2_kitchen/auto")     # reaches a server started inside
            quota.record(P, M, 900, 100, 1000, 0.4, operation="planner")
            with quota.attribute(task="t1"):
                quota.record(P, M, 400, 100, 500, 0.3, operation="chat")
        self.assertNotIn("ORBIT_TRIAL_ID", os.environ)
        report = "\n".join(quota.report_lines())
        self.assertIn("2/T2_kitchen/auto: groq/openai/gpt-oss-120b 2 requests, 1500 tokens", report)
        self.assertIn("t1: groq/openai/gpt-oss-120b 1 requests, 500 tokens", report)
        self.assertIn("planner:", report)
        e = quota.estimate(P, M)
        self.assertIsNotNone(e)
        self.assertIn("ESTIMATE", "\n".join(quota.status_lines(P, M)))

    def test_switches_are_recorded_and_never_automatic_in_an_experiment(self):
        os.environ.update(ORBIT_PROVIDER_SWITCH="auto", CEREBRAS_API_KEY="csk-" + "k" * 20, ORBIT_LLM_FALLBACKS="cerebras:gpt-oss-120b")
        self.assertEqual(quota.switch_policy(), "auto")
        self.assertEqual(quota.alternatives(P, M), [("cerebras", "gpt-oss-120b")])
        os.environ["ORBIT_TRIAL_ID"] = "2/T4_redbox/auto"
        self.assertEqual(quota.switch_policy(), "off")
        quota.record_switch(P, M, "cerebras", "gpt-oss-120b", "test")
        self.assertTrue(any("PROVIDER CHANGE" in m and "during an experiment trial" in m for _, m in self.logs))
        self.assertIn("during trial 2/T4_redbox/auto", "\n".join(quota.report_lines()))

    def test_no_key_appears_in_the_store_or_report(self):
        secret = "gsk_" + "S" * 40
        with mock.patch.dict(os.environ, {"GROQ_API_KEY": secret}):
            quota.record_error(P, M, 401, f"Invalid API Key {secret}")
            quota.record_error(P, M, None, f"connection reset (key {secret})")
            text = open(quota.DB_PATH, "rb").read().decode("latin-1") + "\n".join(quota.report_lines())
        self.assertNotIn(secret, text)



class DisplayRobustnessTest(_Base):
    def test_status_never_raises_for_odd_model_values(self):
        # live regression 2026-12-06: a mocked client's model object reached sqlite and stopped orbit_chat at start
        lines = quota.status_lines("groq", mock.Mock())
        self.assertTrue(lines)
        self.assertTrue(any(quota.UNAVAILABLE in l for l in lines))


if __name__ == "__main__":
    unittest.main()
