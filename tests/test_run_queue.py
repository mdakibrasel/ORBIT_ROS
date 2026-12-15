"""Offline tests for tools/live/run_queue.py (no Webots, no job started)."""
import os, sys, unittest
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "tools", "live"))
import run_queue


class RunQueueTest(unittest.TestCase):
    def test_job_without_end_line_is_open(self):
        log = "START 01:00:00 a\nEND a EXIT=0\nSTART 02:00:00 b\nNOTE 02:01:00 b stalled\n"
        self.assertEqual(run_queue.open_jobs(log), ["b"])

    def test_repeated_job_name_is_open_until_its_own_end(self):
        self.assertEqual(run_queue.open_jobs("START 1 a\nEND a EXIT=0\nSTART 2 a\n"), ["a"])
        self.assertEqual(run_queue.open_jobs("START 1 a\nEND a EXIT=0\nSTART 2 a\nEND a EXIT=1\n"), [])

    def test_job_arguments_and_environment(self):
        self.assertEqual(run_queue.parse_job("n=tools/x.py,--repeats,3,env:MODEL=a=b.pt"),
                         ("n", ["tools/x.py", "--repeats", "3"], {"MODEL": "a=b.pt"}))

    def test_argument_with_commas_when_split_at_spaces(self):
        self.assertEqual(run_queue.parse_job("n=x.py out.jsonl 8 pivot 3,4")[1], ["x.py", "out.jsonl", "8", "pivot", "3,4"])

    def test_phase_is_over_only_by_its_own_done_or_abort_line(self):
        self.assertFalse(run_queue.phase_over("NOTE t phase17 queued: a\nALL DONE phase17b t\n", "phase17"))
        self.assertTrue(run_queue.phase_over("x\nALL DONE phase17 t\n", "phase17"))
        self.assertTrue(run_queue.phase_over("x\nABORT t phase17: Webots not running before a\n", "phase17"))


if __name__ == "__main__":
    unittest.main()
