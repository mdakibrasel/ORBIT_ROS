"""orbit_ros/nao/regression.py: the station dashboard reports only what a real full test report says."""
import json, os, tempfile, time, unittest

from orbit_ros.nao import regression


def report(d, name, counts, tests=(), started="2026-12-06T07:29:30Z"):
    p = os.path.join(d, name)
    json.dump({"started": started, "counts": counts, "tests": [{"nodeid": n, "status": s} for n, s in tests]}, open(p, "w"))
    return p


class RegressionStatusTest(unittest.TestCase):
    def test_newest_full_run_wins_and_partial_runs_are_ignored(self):
        with tempfile.TemporaryDirectory() as d:
            report(d, "tests_a.json", {"PASSED": 400, "FAILED": 1, "NOT RUN": 0})
            time.sleep(0.02)
            report(d, "tests_b.json", {"PASSED": 10, "FAILED": 0, "NOT RUN": 390})       # a -k run: not a full run
            run = regression.latest_full_run(d)
            self.assertEqual((run["total"], run["passed"], run["failed"]), (401, 400, 1))
            self.assertEqual(regression.summary(run), "400/401 passed, 1 failed")
            self.assertEqual(regression.when(run), "06 Dec 07:29 UTC")

    def test_no_report_means_no_claim(self):
        with tempfile.TemporaryDirectory() as d:
            self.assertIsNone(regression.latest_full_run(d))
            self.assertIsNone(regression.summary(None))
            self.assertIsNone(regression.for_tool(None, "go_to_room"))

    def test_tests_naming_a_tool_exclude_longer_tool_names(self):
        run = {"tests": [("tests/x.py::T::test_turn_left", "PASSED"), ("tests/x.py::T::test_turn_to_object_ok", "PASSED"),
                         ("tests/x.py::T::test_turn_rejects", "FAILED")]}
        self.assertEqual(regression.for_tool(run, "turn", ["turn", "turn_to_object"]), "turn: 2 tests, 1 passed, 1 failed")
        self.assertEqual(regression.for_tool(run, "turn_to_object", ["turn", "turn_to_object"]),
                         "turn_to_object: 1 test, all passed")
        self.assertIsNone(regression.for_tool(run, "wave"))


if __name__ == "__main__":
    unittest.main()


def test_selected_folders_or_filters_are_not_a_full_run():
    from orbit_ros.nao.regression import selects_whole_suite as whole
    assert whole(None) and whole([]) and whole(["-q"]) and whole(["tests", "-q", "-p", "no:cacheprovider", "-x"])
    assert whole(["-p", "no:cacheprovider", "--tb", "short", "."])
    assert not whole(["tests/nao", "tests/metatool", "-q", "-p", "no:cacheprovider", "-x"])
    assert not whole(["tests/test_dashboard.py"]) and not whole(["tests/nao/test_x.py::test_y"])
    # -k / -m are judged by the report itself: what they deselect is recorded as NOT RUN (and a full run has none)
    assert whole(["-m", "not live", "-q"]) and whole(["-k", "grasp"])


def test_latest_full_run_skips_a_large_partial_run(tmp_path):
    import json, os, time
    from orbit_ros.nao import regression
    def rep(name, args, n, mtime):
        p = tmp_path / name
        p.write_text(json.dumps({"started": name, "args": args, "counts": {"PASSED": n}, "tests": []}))
        os.utime(p, (mtime, mtime))
    now = time.time()
    rep("tests_full.json", ["-q"], 600, now - 100)
    rep("tests_partial.json", ["tests/nao", "-q"], 556, now)
    run = regression.latest_full_run(str(tmp_path))
    assert run["started"] == "tests_full.json" and run["total"] == 600
    p = tmp_path / "tests_k.json"                       # -k that deselected tests: NOT RUN > 0, not a full run
    p.write_text(json.dumps({"started": "k", "args": ["-k", "grasp"], "counts": {"PASSED": 400, "NOT RUN": 200}, "tests": []}))
    os.utime(p, (now + 10, now + 10))
    assert regression.latest_full_run(str(tmp_path))["started"] == "tests_full.json"
