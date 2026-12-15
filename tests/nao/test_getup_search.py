"""Get-up search tool (fix log #114): a frame list rejected as too fast is slowed in EVERY short segment, so the
rocking trials, whose fast segments come after frames[1], can execute; on 8 Dec all 8 of them were written with motion
null without moving. Pure checks of the tool's frame handling; the trials themselves are live."""
import importlib.util
import os
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
spec = importlib.util.spec_from_file_location("getup_back_search", os.path.join(ROOT, "tools", "live", "getup_back_search.py"))
gbs = importlib.util.module_from_spec(spec)
spec.loader.exec_module(gbs)


class SlowDownTest(unittest.TestCase):
    def test_every_short_segment_is_slowed_long_ones_kept(self):
        frames = gbs.legsdrop_frames({"side": "right", "leg_up": 1.2, "hyp": -0.6, "t_drop": 0.35, "rock": 2})
        slowed = gbs.slow_short_segments(frames)
        self.assertEqual(len(slowed), len(frames))
        for (t0, f0), (t1, f1) in zip(frames, slowed):
            self.assertIs(f0, f1)                                  # poses unchanged
            self.assertAlmostEqual(t1, t0 + 0.05 if t0 < 0.8 else t0)
        # the rocking swings are segments 1..4, after frames[1]: the old retry never slowed segments 2-4
        swings = [t for t, _ in frames[1:5]]
        self.assertTrue(all(t < 0.8 for t in swings))
        self.assertTrue(all(t1 > t0 for t0, t1 in zip(swings, [t for t, _ in slowed[1:5]])))

    def test_repeated_slow_down_stops_at_the_threshold(self):
        frames = [(0.3, {}), (1.0, {})]
        for _ in range(20):
            frames = gbs.slow_short_segments(frames)
        self.assertGreaterEqual(frames[0][0], 0.8)
        self.assertLess(frames[0][0], 0.85 + 1e-9)
        self.assertEqual(frames[1][0], 1.0)

    def test_rocking_family_selects_the_eight_unexecuted_trials(self):
        trials = [p for p in gbs.combos(gbs.LEGSDROP_GRID) if p["rock"] > 0]
        self.assertEqual(len(trials), 8)
        self.assertEqual({p["side"] for p in trials}, {"right", "left"})



class PivotFamilyTest(unittest.TestCase):
    """Fix log #121: arms behind the back as props, legs up then swung forward and apart (B-Human principle)."""

    def test_pivot_pose_is_symmetric_with_arms_behind_and_legs_up(self):
        for p in gbs.combos(gbs.PIVOT_GRID):
            frames = gbs.pivot_frames(p)
            for _, f in frames:
                self.assertEqual(f["LShoulderPitch"], f["RShoulderPitch"])
                self.assertGreater(f["LShoulderPitch"], 1.57)          # past "along the body": behind the back
                self.assertAlmostEqual(f["LShoulderRoll"], -f["RShoulderRoll"])
                self.assertAlmostEqual(f["LHipPitch"], f["RHipPitch"])
            legs_up, swing = frames[1][1], frames[3][1]
            self.assertLess(legs_up["LHipPitch"], -1.5)                # legs close to vertical
            self.assertGreater(swing["LHipPitch"], legs_up["LHipPitch"])   # then forward and down
            self.assertGreater(swing["LHipRoll"], 0)                   # spread: left leg out to the left
            self.assertLess(swing["RHipRoll"], 0)

    def test_pivot_grid_has_eight_trials(self):
        self.assertEqual(len(gbs.combos(gbs.PIVOT_GRID)), 8)


class StartCheckTest(unittest.TestCase):
    """9 Dec pivot n=3: lie_down vetoed, robot fell onto its back in setup -> must not count as a trial start."""

    def test_vetoed_lie_down_is_not_a_start_even_when_lying_back(self):
        self.assertIsNotNone(gbs.start_error("vetoed", "lying_back"))

    def test_lie_down_ok_but_not_on_back_is_not_a_start(self):
        self.assertEqual(gbs.start_error("ok", "sitting"), "did not start on the back")

    def test_valid_start(self):
        self.assertIsNone(gbs.start_error("ok", "lying_back"))


class _FakeNao:
    """Records routines; raises the motor-velocity error for the first `too_fast` calls."""
    def __init__(self, too_fast=0, error="velocity of LHipPitch too high"):
        self.calls, self.too_fast, self.error = [], too_fast, error

    def play_routine(self, routine, stopped):
        self.calls.append(routine)
        if len(self.calls) <= self.too_fast: raise ValueError(self.error)
        return {"status": "ok"}


class JointResetTest(unittest.TestCase):
    """Fix log #130: before the load_scene reset, a body off its feet gets its joints driven to STAND (real motion)."""

    def test_only_a_standing_body_skips_the_reset(self):
        self.assertFalse(gbs.needs_joint_reset("standing"))
        for posture in ("lying_back", "lying_front", "sitting"):
            self.assertTrue(gbs.needs_joint_reset(posture))

    def test_reset_plays_stand_targets_while_lying_without_balance(self):
        nao = _FakeNao()
        self.assertEqual(gbs.joints_to_stand(nao), "ok")
        r = nao.calls[0]
        self.assertEqual(r.frames[-1][1], gbs.STAND)
        self.assertTrue(r.lying)
        self.assertFalse(r.balance)

    def test_too_fast_reset_is_slowed_then_played(self):
        nao = _FakeNao(too_fast=2)
        self.assertEqual(gbs.joints_to_stand(nao), "ok")
        self.assertEqual(len(nao.calls), 3)
        self.assertGreater(nao.calls[2].frames[0][0], nao.calls[0].frames[0][0])

    def test_other_rejection_is_reported_not_retried(self):
        nao = _FakeNao(too_fast=1, error="unknown joint")
        self.assertEqual(gbs.joints_to_stand(nao), "rejected")
        self.assertEqual(len(nao.calls), 1)


class SelectTrialsTest(unittest.TestCase):
    """Targeted rerun of pivot n=3-7 keeps the grid numbering and parameters; n=0-2 are not repeated."""

    def setUp(self):
        self.grid = [("pivot", p) for p in gbs.combos(gbs.PIVOT_GRID)]

    def test_all_trials_numbered_by_default(self):
        self.assertEqual([n for n, _, _ in gbs.select_trials(self.grid)], list(range(8)))

    def test_only_keeps_requested_indices_with_their_params(self):
        sel = gbs.select_trials(self.grid, "3,4,5,6,7")
        self.assertEqual([n for n, _, _ in sel], [3, 4, 5, 6, 7])
        for n, fam, p in sel:
            self.assertEqual((fam, p), self.grid[n])

    def test_index_outside_grid_is_refused(self):
        with self.assertRaises(ValueError):
            gbs.select_trials(self.grid, "7,8")


if __name__ == "__main__":
    unittest.main()
