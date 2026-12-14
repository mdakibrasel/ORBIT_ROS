"""Run monitoring (orbit_ros/monitor.py) and the five-way pytest report (orbit_ros/test_report.py), without robot or LLM."""
import glob, json, os, subprocess, sys, tempfile, textwrap, time, unittest
from unittest import mock

from orbit_ros import monitor, test_report

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def _run(code, env_extra, cwd=ROOT):
    env = dict(os.environ, PYTHONUTF8="1", **env_extra)
    return subprocess.run([sys.executable, "-c", textwrap.dedent(code)], cwd=cwd, env=env, capture_output=True, text=True, timeout=120)


class RedactTest(unittest.TestCase):
    def test_known_key_shapes_are_removed(self):
        for secret in ("gsk_" + "a1B2" * 10, "sk-" + "Z9y8" * 8, "AIza" + "Q" * 30, "ghp_" + "x" * 30):
            out = monitor.redact(f"sending {secret} now")
            self.assertNotIn(secret, out); self.assertIn("[REDACTED]", out)

    def test_header_and_assignment_forms(self):
        self.assertEqual(monitor.redact("Authorization: Bearer abc.def-123456"), "Authorization: Bearer [REDACTED]")
        self.assertEqual(monitor.redact("curl -H 'x' bearer abcdefgh123"), "curl -H 'x' bearer [REDACTED]")
        self.assertNotIn("hunter22", monitor.redact("password=hunter22"))
        self.assertNotIn("s3cr3tvalue", monitor.redact('{"api_key": "s3cr3tvalue"}'))

    def test_values_of_secret_environment_variables(self):
        with mock.patch.dict(os.environ, {"SOME_PROVIDER_API_KEY": "plainvalue-without-prefix"}):
            self.assertEqual(monitor.redact("x plainvalue-without-prefix y"), "x [REDACTED] y")

    def test_ordinary_text_is_kept(self):
        text = "tool go_to_room -> ok (2.31 s) on tcp://127.0.0.1:1236/orbit_nao"
        self.assertEqual(monitor.redact(text), text)


class SessionTest(unittest.TestCase):
    """setup() changes process-wide logging, so each case runs in its own interpreter."""

    def test_console_file_redaction_and_summary(self):
        with tempfile.TemporaryDirectory() as d:
            p = _run("""
                import time, logging
                from orbit_ros import monitor
                monitor.setup("unit")
                log = monitor.get("llm")
                log.info("call with gsk_%s", "A" * 30)
                with monitor.timed("mcp", "tool go_to_room", key="tool_call", level=logging.INFO): time.sleep(0.01)
                monitor.stats.count("tool_calls")
                try: 1 / 0
                except ZeroDivisionError as e: monitor.error("chat", "request failed", exc=e, cause="bad divisor", recovery="none")
                monitor.recovery("dock", "reattach", ok=True)
                for i in range(50): monitor.progress("walk", "k", f"step {i}", every_s=60)
            """, {"ORBIT_LOG_DIR": d, "NO_COLOR": "1"})
            self.assertEqual(p.returncode, 0, p.stderr)
            self.assertEqual(p.stdout, "")                                    # stdout stays free for the MCP protocol
            err = p.stderr
            self.assertNotIn("A" * 30, err)
            self.assertRegex(err, r"\d\d:\d\d:\d\d\.\d{3} INFO  llm\s+call with gsk_\[REDACTED\]")
            self.assertIn("ERROR chat", err)
            self.assertIn("cause: bad divisor | recovery: none", err)
            self.assertNotIn("Traceback", err)                                # traceback only in the file unless ORBIT_DEBUG=1
            self.assertEqual(err.count("step "), 1)                           # progress is rate limited on the console
            self.assertIn("run summary (unit)", err)
            self.assertIn("tool_calls=1", err); self.assertIn("errors=1", err); self.assertIn("recoveries_ok=1", err)
            self.assertRegex(err, r"tool_call: n=1 median=\d")
            files = glob.glob(os.path.join(d, "unit_*.log"))
            self.assertEqual(len(files), 1)
            body = open(files[0], encoding="utf-8").read()
            self.assertIn("Traceback", body); self.assertIn("ZeroDivisionError", body)
            self.assertEqual(body.count("step "), 50)                         # the file keeps every progress line
            self.assertNotIn("A" * 30, body)
            self.assertRegex(body, r"\d{4}-\d\d-\d\dT\d\d:\d\d:\d\d\.\d{3}Z ERROR")

    def test_debug_mode_prints_tracebacks(self):
        with tempfile.TemporaryDirectory() as d:
            p = _run("""
                from orbit_ros import monitor
                monitor.setup("unit", summary=False)
                try: raise KeyError("x")
                except KeyError as e: monitor.error("chat", "boom", exc=e)
            """, {"ORBIT_LOG_DIR": d, "ORBIT_DEBUG": "1"})
            self.assertIn("Traceback", p.stderr)

    def test_retention_removes_old_and_surplus_logs(self):
        with tempfile.TemporaryDirectory() as d:
            for i in range(6):
                path = os.path.join(d, f"x_{i}.log"); open(path, "w").close()
                age = time.time() - (30 * 86400 if i == 0 else i)
                os.utime(path, (age, age))
            open(os.path.join(d, "keep.txt"), "w").close()
            monitor._retention(d, keep_days=14, keep_files=3)
            self.assertEqual(sorted(os.listdir(d)), ["keep.txt", "x_1.log", "x_2.log", "x_3.log"])


class ClassifyTest(unittest.TestCase):
    def rep(self, when, outcome, reason=""):
        r = mock.Mock(spec=["when", "failed", "skipped", "passed", "longrepr"])
        r.when, r.failed, r.skipped, r.passed = when, outcome == "failed", outcome == "skipped", outcome == "passed"
        r.longrepr = ("f.py", 1, "Skipped: " + reason) if outcome == "skipped" else None
        return r

    def test_status_rules(self):
        c = test_report.classify
        self.assertEqual(c(self.rep("setup", "failed")), "BLOCKED")
        self.assertEqual(c(self.rep("setup", "skipped", "mcp package not installed")), "BLOCKED")
        self.assertEqual(c(self.rep("call", "skipped", "slow on purpose")), "SKIPPED")
        self.assertEqual(c(self.rep("call", "passed")), "PASSED")
        self.assertEqual(c(self.rep("call", "failed")), "FAILED")
        self.assertEqual(c(self.rep("teardown", "failed"), "PASSED"), "FAILED")
        self.assertEqual(c(self.rep("teardown", "passed"), "PASSED"), "PASSED")
        self.assertIsNone(c(self.rep("setup", "passed")))


class ReportPluginTest(unittest.TestCase):
    def test_real_pytest_session(self):
        with tempfile.TemporaryDirectory() as d, tempfile.TemporaryDirectory() as logs:
            with open(os.path.join(d, "conftest.py"), "w") as fh:
                fh.write('pytest_plugins = ("orbit_ros.test_report",)\n')
            with open(os.path.join(d, "test_sample.py"), "w") as fh:
                fh.write(textwrap.dedent("""
                    import pytest
                    @pytest.fixture
                    def broken(): raise RuntimeError("fixture down")
                    def test_ok(): pass
                    def test_bad(): assert 1 == 2
                    def test_skip(): pytest.skip("not today")
                    def test_prereq(): pytest.skip("mcp package not installed")
                    def test_setup_error(broken): pass
                    def test_deselected(): pass
                """))
            env = dict(os.environ, ORBIT_LOG_DIR=logs, PYTHONPATH=ROOT, PYTHONUTF8="1")
            p = subprocess.run([sys.executable, "-m", "pytest", "-q", "-p", "no:cacheprovider", "-k", "not deselected", d],
                               cwd=d, env=env, capture_output=True, text=True, timeout=120)
            self.assertIn("ORBIT test report", p.stdout, p.stdout + p.stderr)
            self.assertIn("PASSED=1  FAILED=1  SKIPPED=1  BLOCKED=2  NOT RUN=1", p.stdout)
            data = json.load(open(glob.glob(os.path.join(logs, "tests_*.json"))[0], encoding="utf-8"))
            status = {r["nodeid"].rsplit("::", 1)[-1]: r["status"] for r in data["tests"]}
            self.assertEqual(status, {"test_ok": "PASSED", "test_bad": "FAILED", "test_skip": "SKIPPED",
                                      "test_prereq": "BLOCKED", "test_setup_error": "BLOCKED", "test_deselected": "NOT RUN"})
            self.assertEqual(data["exitstatus"], 1)



class ClosedStreamTest(unittest.TestCase):
    def test_console_handler_skips_a_closed_stream(self):
        import io, logging
        stream = io.StringIO(); h = monitor._ConsoleHandler(stream); stream.close()
        with mock.patch.object(logging, "raiseExceptions", True), mock.patch("sys.stderr", io.StringIO()) as err:
            h.emit(logging.LogRecord("orbit", logging.INFO, __file__, 1, "summary line", None, None))
        self.assertEqual(err.getvalue(), "")


if __name__ == "__main__":
    unittest.main()
