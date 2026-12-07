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
