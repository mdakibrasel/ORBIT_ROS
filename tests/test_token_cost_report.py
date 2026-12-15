"""Offline tests for tools/token_cost_report.py on a temporary usage database and pricing file."""
import json, os, sqlite3, sys, tempfile, time, unittest
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT); sys.path.insert(0, os.path.join(ROOT, "tools"))
import token_cost_report as tcr

SCHEMA = ("CREATE TABLE requests(id INTEGER PRIMARY KEY AUTOINCREMENT, t REAL NOT NULL, provider TEXT, model TEXT, prompt_tokens INTEGER, "
          "completion_tokens INTEGER, total_tokens INTEGER, estimated INTEGER DEFAULT 0, latency_s REAL, status TEXT, http_code INTEGER, "
          "reason TEXT, trial TEXT, task TEXT, operation TEXT, pid INTEGER, key_id TEXT)")
PRICES = {"currency": "USD", "models": [
    {"provider": "groq", "model": "m1", "input": 1.0, "output": 2.0, "source_url": "u", "retrieved": "2026-12-01"},
    {"provider": "google-gemini", "model": "g1", "input": 0.5, "output": 4.0, "source_url": "u", "retrieved": "2026-12-01"}]}


class TokenCostReportTest(unittest.TestCase):
    def setUp(self):
        self.d = tempfile.mkdtemp()
        self.db = os.path.join(self.d, "u.db"); self.pr = os.path.join(self.d, "p.json")
        json.dump(PRICES, open(self.pr, "w"))
        c = sqlite3.connect(self.db); c.execute(SCHEMA)
        self.t0 = 1796800000.0
        rows = [(self.t0 + 10, "groq", "m1", 1000, 100, "ok", 1), (self.t0 + 20, "groq", "m1", None, None, "rate limit (per minute)", 1),
                (self.t0 + 30, "gemini", "g1", 2000, 500, "ok", 2), (self.t0 + 40, "other", "x", 10, 10, "ok", 3),
                (self.t0 + 99999, "groq", "m1", 5000, 0, "ok", 4)]
        c.executemany("insert into requests(t,provider,model,prompt_tokens,completion_tokens,status,pid) values(?,?,?,?,?,?,?)", rows)
        c.commit(); c.close()

    def run_report(self, *runs):
        return tcr.main(["--db", self.db, "--pricing", self.pr, *runs])

    def test_cost_per_model_uses_price_file_and_gemini_alias(self):
        r = self.run_report()["by_model"]
        self.assertAlmostEqual(r["groq m1"]["cost_usd"], (6000 * 1.0 + 100 * 2.0) / 1e6)
        self.assertAlmostEqual(r["gemini g1"]["cost_usd"], (2000 * 0.5 + 500 * 4.0) / 1e6)

    def test_refused_requests_counted_but_free(self):
        g = self.run_report()["by_model"]["groq m1"]
        self.assertEqual((g["requests"], g["ok"], g["refused"]), (3, 2, 1))

    def test_unpriced_model_is_unknown_not_guessed(self):
        o = self.run_report()["by_model"]["other x"]
        self.assertEqual((o["cost_usd"], o["cost_unknown_calls"]), (0.0, 1))

    def test_run_window_selects_calls_between_stamp_and_last_file(self):
        stamp = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime(self.t0))
        run = os.path.join(self.d, f"plan_repair_{stamp}"); os.makedirs(run)
        f = os.path.join(run, "summary.json"); open(f, "w").write("{}")
        os.utime(f, (self.t0 + 35, self.t0 + 35))
        r = self.run_report(run)["runs"][os.path.basename(run)]["by_model"]
        self.assertEqual(sorted(r), ["gemini g1", "groq m1", "other x"])  # t0+40 is inside the 5 s grace
        self.assertEqual(r["groq m1"]["input_tokens"], 1000)             # the t0+99999 call is outside

    def _rewritten_run(self):
        run = os.path.join(self.d, "plan_repair_" + time.strftime("%Y%m%dT%H%M%SZ", time.gmtime(self.t0))); os.makedirs(run)
        f = os.path.join(run, "summary.json"); open(f, "w").write("{}")
        os.utime(f, (self.t0 + 5 * 86400, self.t0 + 5 * 86400))
        return run

    def test_rewritten_file_times_are_rejected_not_used_as_the_run_end(self):
        # 14 Dec 2026: every results file was rewritten at 06:20 UTC, so four runs of 8-9 Dec got all later calls
        with self.assertRaises(ValueError): self.run_report(self._rewritten_run())

    def test_explicit_end_and_pid_select_only_the_calls_of_the_run(self):
        run = self._rewritten_run()
        end = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime(self.t0 + 60))
        r = self.run_report(f"{run}@{end}")["runs"][os.path.basename(run)]["by_model"]
        self.assertEqual(r["groq m1"]["input_tokens"], 1000)
        r = self.run_report(f"{run}@{end}#1")["runs"][os.path.basename(run)]["by_model"]
        self.assertEqual(list(r), ["groq m1"])

    def test_folder_without_stamp_is_rejected(self):
        with self.assertRaises(ValueError): tcr.run_window(self.d)


if __name__ == "__main__":
    unittest.main()
