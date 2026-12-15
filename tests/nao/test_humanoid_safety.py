import csv, os, tempfile, unittest
from orbit_ros.nao.humanoid import HumanoidSession, FakeNao


def session(extra=()):
    s = HumanoidSession(sim="fake", log_dir=False, backend=FakeNao(extra_obstacles=extra))
    s.load_scene("living_room")
    return s


class SafetyAndMetrics(unittest.TestCase):
    def test_clean_corners_and_directions(self):
        s = session()
        r = s.robot_call("clean_corners", {"room": "living_room"})
        self.assertEqual(r["status"], "ok", r["message"]); self.assertGreaterEqual(len(r["data"]["corners_done"]), 1)
        # furniture blocks some living-room corners (table 1 and the bookshelf the north-west one): each must be
        # reported, never silently skipped
        self.assertEqual(len(r["data"]["corners_done"]) + len(r["data"]["corners_blocked"]), 4, r["message"])
        self.assertIn("living_room@(0,4.5)", r["data"]["corners_blocked"])
        self.assertEqual(s.collisions, 0)
        for d in ("left", "right", "forward", "backward"):
            r = s.robot_call("clean_direction", {"direction": d, "steps": 1})
            self.assertIn(r["status"], ("ok", "vetoed"), r["message"])
        self.assertEqual(s.robot_call("clean_direction", {"direction": "up"})["status"], "rejected")

    def test_turn_and_walk_accuracy(self):
        s = session()
        s.robot_call("turn", {"direction": "left", "degrees": 60}); s.robot_call("walk_forward", {"steps": 1})
        r = s.robot_call("motion_accuracy")["data"]
        self.assertTrue(r["turning"]["pass"]); self.assertTrue(r["walking"]["pass"]); self.assertEqual(r["samples"], 2)

    def test_scan_obstacles(self):
        d = session().robot_call("scan_obstacles")["data"]
        self.assertEqual(len(d["rays"]), 5)

    def test_unmapped_obstacle_is_detected_and_avoided(self):
        s = session()
        r = s.robot_call("go_to", {"x": 4.6, "y": 3.1})                  # off the dock, onto the open room axis
        self.assertEqual(r["status"], "ok", r["message"])
        s.nao.obstacles.append({"label": "box", "x": 2.8, "y": 3.1, "sx": 0.3, "sy": 0.3})      # on the way, not on the map
        r = s.robot_call("go_to", {"x": 1.5, "y": 3.1})
        self.assertEqual(r["status"], "ok", r["message"])
        self.assertGreaterEqual(s.replans, 1); self.assertTrue(s.detections)
        self.assertEqual(s.collisions, 0)
        self.assertTrue(s.robot_call("verify_task")["data"]["passed"])

    def test_short_turn_steps_back_and_replans_instead_of_failing(self):
        # fix log #78: a turn that comes out short with the robot upright (a sole caught on the station deck's edge)
        s = session()
        real, stuck = s.nao.play, {"n": 0}
        def play(motion):
            if motion.startswith("turn_") and stuck["n"] == 0:
                stuck["n"] += 1; return None                 # this turn does not turn at all
            return real(motion)
        s.nao.play = play
        r = s.robot_call("go_to", {"x": 3.5, "y": 2.9})
        self.assertEqual(r["status"], "ok", r["message"])
        self.assertEqual(stuck["n"], 1)
        self.assertTrue(any("degrees instead of" in m for m in s.replan_log), s.replan_log)
        self.assertEqual(s.collisions, 0)

    def test_short_turns_are_bounded(self):
        s = session()
        real = s.nao.play
        s.nao.play = lambda motion: None if motion.startswith("turn_") else real(motion)     # no turn ever turns
        r = s.robot_call("go_to", {"x": 3.5, "y": 2.9})
        self.assertEqual(r["status"], "failed")
        self.assertIn("degrees instead of", r["message"])
        self.assertLessEqual(sum("degrees instead of" in m for m in s.replan_log), 6)

    def test_brush_and_coverage(self):
        s = session()
        s.robot_call("clean", {"mode": "vacuum"}); s.robot_call("walk_forward", {"steps": 2})
        d = s.robot_call("verify_cleaning")["data"]
        self.assertTrue(d["brush_ok"]); self.assertGreater(d["coverage"]["house_covered"], 0)

    def test_clean_house_full_coverage_and_csv(self):
        s = session()
        r = s.robot_call("clean_house", {"pattern": "quick"})
        self.assertEqual(r["status"], "ok", r["message"])
        m = s.metrics()
        self.assertGreater(m["coverage_pct"], 20); self.assertGreater(m["distance_m"], 5); self.assertEqual(m["collisions"], 0)
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "m.csv"); s.export_csv(p, model="scripted", run=1); s.export_csv(p, model="scripted", run=2)
            rows = list(csv.DictReader(open(p, encoding="utf-8")))
        self.assertEqual(len(rows), 2); self.assertEqual(rows[0]["model"], "scripted")

    def test_pause_stops_coverage(self):
        s = session()
        s.robot_call("clean", {"mode": "vacuum"}); s.robot_call("pause_cleaning")
        n = len(s.covered); s.robot_call("walk_forward", {"steps": 2})
        self.assertEqual(len(s.covered), n)


if __name__ == "__main__":
    unittest.main()


class TestBrushPlateGuard(unittest.TestCase):
    """The deployed floor brush (0.34 x 0.25 m plate centred 0.32 m ahead) is part of the robot for the guard: it must not be
    pushed into a wall by a stride nor swung into one by a turn (2026-12-04: NAO walked over and through the brush)."""
    WALL = {"label": "wall", "x": 5.0, "y": 4.0, "sx": 0.1, "sy": 8.0}      # its face at x = 4.95
    ROOM = (10.0, 8.0)

    def guard(self, brush=True):
        from orbit_ros.nao.humanoid import HumanoidGuard, BRUSH_D, BRUSH_HALF_LEN, BRUSH_HALF_W
        g = HumanoidGuard()
        g.brush = (BRUSH_D, BRUSH_HALF_LEN, BRUSH_HALF_W) if brush else None
        return g

    def test_stride_that_pushes_the_plate_into_a_wall_is_vetoed(self):
        pose = (4.95 - 0.85, 4.0, 0.0)          # the body would stop 0.45 m from the wall, the plate front 0.04 m past it
        self.assertIsNone(self.guard(False).check("forward", pose, self.ROOM, [self.WALL], []))
        why = self.guard().check("forward", pose, self.ROOM, [self.WALL], [])
        self.assertIn("cleaning brush", why)

    def test_stride_parallel_to_the_wall_is_allowed(self):
        self.assertIsNone(self.guard().check("forward", (4.95 - 0.6, 4.0, 90.0), self.ROOM, [self.WALL], []))

    def test_turn_that_swings_the_plate_into_a_wall_is_vetoed(self):
        pose = (4.95 - 0.52, 4.0, 0.0)          # plate front 0.03 m from the wall; its corners reach 0.506 m when turned 14 deg
        self.assertIsNone(self.guard(False).check("turn_left_40", pose, self.ROOM, [self.WALL], []))
        self.assertIn("cleaning brush", self.guard().check("turn_left_40", pose, self.ROOM, [self.WALL], []))

    def test_turn_with_room_for_the_plate_is_allowed(self):
        self.assertIsNone(self.guard().check("turn_left_180", (4.95 - 0.6, 4.0, 0.0), self.ROOM, [self.WALL], []))

    def test_a_plate_already_touching_may_back_out(self):
        pose = (4.95 - 0.45, 4.0, 0.0)          # plate already 0.04 m inside the wall (e.g. after a drifting stride)
        self.assertIsNone(self.guard().check("backward", pose, self.ROOM, [self.WALL], []))
        self.assertIsNotNone(self.guard().check("forward_short", pose, self.ROOM, [self.WALL], []))

    def test_outer_wall_and_no_go_zone_count_for_the_plate(self):
        g = self.guard()
        self.assertIn("outer wall", g.check("forward", (9.2, 4.0, 0.0), self.ROOM, [], []))
        zone = {"x": 3.0, "y": 4.0, "r": 0.2}
        self.assertIn("no-go zone", g.check("forward", (2.0, 4.0, 0.0), self.ROOM, [], [zone]))

    def test_session_arms_the_plate_check_only_while_cleaning(self):
        from orbit_ros.nao.humanoid import HumanoidSession, FakeNao
        s = HumanoidSession(sim="fake", log_dir=False, memory=False, backend=FakeNao())
        s.load_scene("living_room")
        self.assertIsNone(s.guard.brush)
        s._set_cleaning_active(True)
        self.assertIsNotNone(s.guard.brush)
        s._set_cleaning_active(False)
        self.assertIsNone(s.guard.brush)
