"""pytest plugin: a five-way test report (PASSED, FAILED, SKIPPED, BLOCKED, NOT RUN) on the terminal and in logs/.

BLOCKED: the test could not run because its setup failed or a prerequisite is missing. NOT RUN: collected but never
executed (deselected, or the session stopped first). Only tests whose body ran and passed count as PASSED.
"""
import json, os, platform, re, sys, time

from orbit_ros import monitor

STATUSES = ("PASSED", "FAILED", "SKIPPED", "BLOCKED", "NOT RUN")
_PREREQ = re.compile(r"(?i)not installed|not present|not available|not found|unavailable|missing|requires?\b|needs?\b|"
                     r"no (api )?key|webots|provider|offline|no network")
KEEP_REPORTS = 30


def skip_reason(report):
    lr = report.longrepr
    if isinstance(lr, tuple) and len(lr) == 3:
        return str(lr[2]).removeprefix("Skipped: ")
    return str(lr or "")


def classify(report, previous=None):
    """Status for one runtest report phase, given the status already recorded for the test."""
    if report.when == "setup":
        if report.failed:
            return "BLOCKED"
        if report.skipped:
            return "BLOCKED" if _PREREQ.search(skip_reason(report)) else "SKIPPED"
        return previous
    if report.when == "call":
        if report.skipped:
            if hasattr(report, "wasxfail"):
                return "SKIPPED"
            return "BLOCKED" if _PREREQ.search(skip_reason(report)) else "SKIPPED"
        return "FAILED" if report.failed else "PASSED"
    if report.when == "teardown" and report.failed:
        return "FAILED"
    return previous


class Reporter:
    def __init__(self, config):
        self.config = config
        self.t0 = time.time()
        self.collected = []
        self.deselected = set()
        self.status, self.reason, self.duration = {}, {}, {}
        self.path = None

    def pytest_deselected(self, items):
        self.deselected.update(i.nodeid for i in items)

    def pytest_collection_finish(self, session):
        self.collected = [i.nodeid for i in session.items]

    def pytest_runtest_logreport(self, report):
        nid = report.nodeid
        self.duration[nid] = self.duration.get(nid, 0.0) + (report.duration or 0.0)
        new = classify(report, self.status.get(nid))
        if new and new != self.status.get(nid):
            self.status[nid] = new
            if new in ("FAILED", "BLOCKED", "SKIPPED"):
                self.reason[nid] = (f"{report.when}: " + (skip_reason(report) if report.skipped else
                                    (report.longreprtext.strip().splitlines() or [""])[-1]))[:300]

    def results(self):
        rows = [{"nodeid": n, "status": self.status.get(n, "NOT RUN"), "duration_s": round(self.duration.get(n, 0.0), 3),
                 "reason": monitor.redact(self.reason.get(n, "") or ("not executed" if n not in self.status else ""))}
                for n in self.collected]
        rows += [{"nodeid": n, "status": "NOT RUN", "duration_s": 0.0, "reason": "deselected"}
                 for n in sorted(self.deselected - set(self.collected))]
        counts = {s: 0 for s in STATUSES}
        for r in rows:
            counts[r["status"]] += 1
        return rows, counts

    def write_json(self, rows, counts, exitstatus):
        directory = monitor.LOG_DIR
        try:
            os.makedirs(directory, exist_ok=True)
            old = sorted(f for f in os.listdir(directory) if f.startswith("tests_") and f.endswith(".json"))
            for f in old[:max(0, len(old) - KEEP_REPORTS + 1)]:
                os.remove(os.path.join(directory, f))
            self.path = os.path.join(directory, f"tests_{time.strftime('%Y%m%dT%H%M%SZ', time.gmtime())}_{os.getpid()}.json")
            data = {"started": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime(self.t0)), "duration_s": round(time.time() - self.t0, 2),
                    "exitstatus": int(exitstatus), "platform": sys.platform, "python": platform.python_version(),
                    "args": [monitor.redact(a) for a in self.config.invocation_params.args], "counts": counts, "tests": rows}
            with open(self.path, "w", encoding="utf-8") as fh:
                json.dump(data, fh, indent=1)
        except OSError as exc:
            self.path = None
            return str(exc)
        return None

    def write_card(self):
        """PASS/FAIL card of this report (orbit_ros/auto_evidence.py -> graphs/tests/), only for reports in the
        project's own logs folder (test sessions with a temporary ORBIT_LOG_DIR get none). ORBIT_TEST_CARDS=0: off."""
        if os.environ.get("ORBIT_TEST_CARDS", "1").strip() == "0": return None
        root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        if os.path.normcase(os.path.abspath(monitor.LOG_DIR)) != os.path.normcase(os.path.join(root, "logs")): return None
        try:
            from orbit_ros import auto_evidence
            return auto_evidence.test_report_card(self.path)
        except Exception as exc:                       # a figure problem never changes the test result
            return f"not drawn ({type(exc).__name__}: {exc})"

    def pytest_terminal_summary(self, terminalreporter, exitstatus):
        rows, counts = self.results()
        problem = None if os.environ.get("ORBIT_TEST_REPORT") == "0" else self.write_json(rows, counts, exitstatus)
        tr = terminalreporter
        tr.write_sep("=", "ORBIT test report")
        tr.write_line("  " + "  ".join(f"{s}={counts[s]}" for s in STATUSES) + f"  ({len(rows)} tests, {time.time() - self.t0:.1f} s)")
        for status in ("FAILED", "BLOCKED"):
            for r in (r for r in rows if r["status"] == status):
                tr.write_line(f"  {status:<8} {r['nodeid']}  {r['reason']}")
        nr = [r for r in rows if r["status"] == "NOT RUN"]
        if nr:
            tr.write_line(f"  NOT RUN  {len(nr)} test(s), e.g. {nr[0]['nodeid']} ({nr[0]['reason']})")
        slow = sorted((r for r in rows if r["duration_s"] > 0), key=lambda r: -r["duration_s"])[:3]
        if slow:
            tr.write_line("  slowest: " + ", ".join(f"{r['nodeid'].rsplit('::', 1)[-1]} {r['duration_s']:.1f}s" for r in slow))
        if self.path:
            tr.write_line(f"  report: {self.path}")
            card = self.write_card()
            if card: tr.write_line(f"  card:   {card}")
        elif problem:
            tr.write_line(f"  report not written: {problem}")


def pytest_configure(config):
    if not config.pluginmanager.has_plugin("orbit-test-report"):
        config.pluginmanager.register(Reporter(config), "orbit-test-report")
