"""v0.16 NAO humanoid in the furnished house (orbit_ros/nao/house.py, orbit_ros/nao/humanoid.py, HumanoidMcpServer, orbit_mcp_server.py
--robot nao). Everything here runs without Webots, with the kinematic FakeNao."""
import json, math, os, subprocess, sys, tempfile, threading, unittest
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT)
from unittest import mock
from orbit_ros.nao.humanoid import (HUMANOID_TOOLS, REACH, FakeNao, HumanoidGuard, HumanoidSession, WebotsNao, validate_humanoid_call)
from orbit_ros.nao.mcp_server import HumanoidMcpServer
from orbit_ros.nao import house

SERVER = os.path.join(ROOT, "orbit_mcp_server.py")

def session(scene="living_room", **k):
    k.setdefault("log_dir", False); s = HumanoidSession(**k); s.load_scene(scene); return s

class SpyNao(FakeNao):
    """Every walking motion that reaches the robot must pass the guard at that moment, from the pose the session reports."""
    def __init__(self, test, *a, **k):
        super().__init__(*a, **k); self.test, self.session = test, None
    def play(self, motion):
        s = self.session
        if s is not None and motion in REACH:
            self.test.assertIsNone(s.guard.check(motion, (self.x, self.y, self.yaw), s.room, s.known_obstacles(), s.zones),
                                   f"guard-vetoed {motion} reached the robot at {(self.x, self.y, self.yaw)}")
        super().play(motion)

class TestHouse(unittest.TestCase):
    def test_rooms_and_items(self):
        self.assertEqual(set(house.ROOMS), {"living_room", "kitchen", "bedroom", "bathroom"})
        labels = {it["label"] for it in house.ITEMS}
        for need in ("sofa", "TV remote", "television", "bed", "fridge", "dining table", "toilet", "bathtub", "wardrobe", "kitchen counter"): self.assertIn(need, labels)
        self.assertNotIn("resident", labels)
        for it in house.ITEMS:
            self.assertEqual(house.room_of(it["x"], it["y"]) is not None, True, it["label"])
            self.assertTrue(0 < it["x"] < house.W and 0 < it["y"] < house.H, it["label"])

    def test_room_start_points_are_free(self):
        for name, (start, _, _) in house.ROOMS.items():
            self.assertEqual(house.room_of(*start[:2]), name)
            for o in house.obstacles():
                self.assertFalse(abs(start[0] - o["x"]) < o["sx"] / 2 + 0.3 and abs(start[1] - o["y"]) < o["sy"] / 2 + 0.3, (name, o["label"]))

    def test_planner_connects_every_pair_of_rooms(self):
        for a, (sa, _, _) in house.ROOMS.items():
            for b, (sb, _, _) in house.ROOMS.items():
                self.assertIsNotNone(house.plan_path(sa[:2], sb[:2], house.obstacles(), HumanoidSession.CLEAR), (a, b))

    def test_planner_refuses_goal_in_furniture(self):
        bed = [i for i in house.ITEMS if i["label"] == "bed"][0]
        self.assertIsNone(house.plan_path((2.5, 2.5), (bed["x"], bed["y"]), house.obstacles(), HumanoidSession.CLEAR))

    def test_world_file_matches_house(self):
        sys.path.insert(0, os.path.join(ROOT, "tools"))
        import make_house_world
        text = make_house_world.house_world()
        with open(make_house_world.OUT, encoding="utf-8") as f: shipped = f.read()   # Webots may re-save the file with its own layout: compare content, not text
        self.assertNotIn("nan", shipped.lower().replace("nao", "").replace("ornament", ""))
        for part in (text, shipped):
            self.assertIn('controller "<extern>"', part); self.assertIn("DEF ORBIT_VIEW Viewpoint", part)
            self.assertIn(f"position {house.W / 2:.3f} {house.H / 2:.3f} 30.000", part)
            self.assertEqual(part.count("Nao {"), 1)
            self.assertNotIn("ResidentSitting", part)
            self.assertIn('EXTERNPROTO "../protos/CleaningBrush.proto"', part)
            self.assertIn('EXTERNPROTO "../protos/OrbitPBRMaterial.proto"', part)
            self.assertIn("OrbitPBRMaterial {", part)
            self.assertNotIn('name "resident_', part)
            self.assertIn('mode "vacuum"', part)
            self.assertIn('DEF NAO_CLEANING_BRUSH CleaningBrush', part)
            for k, it in enumerate(house.ITEMS): self.assertIn(f'name "{it["label"].replace(" ", "_")}_{k}"', part)
            for p in {it["proto"] for it in house.ITEMS if it["proto"]}: self.assertIn(f'EXTERNPROTO "{house.PROTOS[p]}"', part)
        with open(os.path.join(ROOT, "webots", "protos", "OrbitPBRMaterial.proto"), encoding="utf-8") as f:
            self.assertIn("field SFFloat normalMapFactor 0.25", f.read())

class TestMotionAudit(unittest.TestCase):
    def test_low_level_motion_is_logged_with_status_and_pose(self):
        with tempfile.TemporaryDirectory() as d:
            s = session("living_room", sim="fake", log_dir=d, memory=False)
            result = s.robot_call("turn", {"direction": "left", "degrees": 60})
            with open(s.log_path, encoding="utf-8") as fh:
                records = [json.loads(line) for line in fh]

        motions = [record for record in records if record["event"] == "motion"]
        self.assertEqual(result["status"], "ok")
        self.assertEqual(len(motions), 1)
        self.assertEqual(motions[0]["motion"], "turn_left_60")
        self.assertEqual(motions[0]["status"], "ok")
        self.assertEqual(motions[0]["pose"], result["data"])


class TestValidationAndGuard(unittest.TestCase):
    def test_argument_check(self):
        ok = lambda t, a: validate_humanoid_call(t, a, False, False)
        self.assertEqual(ok("walk_forward", {"steps": 3}), [])
        for bad in ({"steps": 0}, {"steps": 7}, {"steps": 2.5}, {"steps": True}, {}, {"steps": "2"}): self.assertNotEqual(ok("walk_forward", bad), [], bad)
        self.assertNotEqual(ok("turn", {"direction": "left", "degrees": 90}), [])
        self.assertNotEqual(ok("go_to_room", {"room": "garage"}), [])
        self.assertNotEqual(ok("go_to_object", {"name": "piano"}), [])
        self.assertNotEqual(ok("go_to", {"x": "1", "y": 2}), []); self.assertNotEqual(ok("go_to", {"x": float("nan"), "y": 2}), [])
        self.assertNotEqual(ok("fly", {}), [])
        self.assertIn("stopped", " ".join(validate_humanoid_call("wave", {}, True, False)))
        self.assertIn("fallen", " ".join(validate_humanoid_call("walk_forward", {"steps": 1}, False, True)))
        self.assertEqual(validate_humanoid_call("stand_up", {}, False, True), [])

    def test_guard(self):
        g, room, obs = HumanoidGuard(), (house.W, house.H), house.obstacles()
        self.assertIsNone(g.check("forward", (4.8, 3.1, 180), room, obs, []))
        self.assertIn("bed", g.check("forward", (7.4, 1.3, 0), room, obs, []))                 # bed edge at x 7.82
        self.assertIn("wall", g.check("forward", (5.5, 3.3, 0), room, obs, []))
        self.assertIn("no-go", g.check("forward", (4.8, 3.1, 180), room, obs, [{"x": 4.4, "y": 3.1, "r": 0.2}]))
        self.assertIsNone(g.check("turn_left_60", (7.4, 1.3, 0), room, obs, []))              # turning on the spot is not a walk

    def test_turn_motions_reach_every_20_degrees(self):
        for target in range(-180, 181, 20):
            yaw = 0
            for m in HumanoidSession.turn_motions(target): yaw += FakeNao.TURN[m]
            self.assertEqual((yaw - target) % 360, 0, target)

class TestSession(unittest.TestCase):
    def test_patrol_without_rooms_visits_all_rooms(self):
        s = session("living_room", sim="fake", memory=False)
        with mock.patch.object(s, "_t_go_to_room", return_value={"status": "ok"}):
            result = s.robot_call("patrol_rooms", {})
        self.assertEqual(result["status"], "ok", result)
        self.assertEqual(result["data"]["visited"], sorted(house.ROOMS))

    def test_patrol_rooms_accepts_a_single_room_name(self):
        s = session("living_room", sim="fake", memory=False)
        with mock.patch.object(s, "_t_go_to_room", return_value={"status": "ok"}):
            result = s._t_patrol_rooms("living_room")

        self.assertEqual(result["status"], "ok", result)
        self.assertEqual(result["data"]["visited"], ["living_room"])

    def test_follow_object_approaches_the_object_from_a_reachable_spot(self):
        s = session("kitchen", sim="fake", memory=False)
        fridge = next(item for item in house.ITEMS if item["label"] == "fridge")

        result = s.follow_object("fridge", seconds=10)

        self.assertEqual(result["status"], "ok", result)
        pose = result["data"]["pose"]
        outside_x = abs(pose["x"] - fridge["x"]) >= fridge["sx"] / 2 + s.CLEAR
        outside_y = abs(pose["y"] - fridge["y"]) >= fridge["sy"] / 2 + s.CLEAR
        self.assertTrue(outside_x or outside_y, pose)

    def test_follow_object_does_not_start_if_its_time_budget_has_expired(self):
        s = session("kitchen", sim="fake", memory=False)
        fridge = next(item for item in house.ITEMS if item["label"] == "fridge")
        with mock.patch.object(s, "_object_spot", return_value=((1.0, 1.0), fridge)), \
             mock.patch.object(s, "_reach_object") as reach, \
             mock.patch("orbit_ros.nao.humanoid.time.monotonic", side_effect=[0.0, 2.0]):
            result = s.follow_object("fridge", seconds=1)

        self.assertEqual(result["status"], "failed")
        reach.assert_not_called()

    def test_wait_for_object_polls_until_visible(self):
        s = session("living_room", sim="fake", memory=False)
        with mock.patch.object(s, "visible_items", side_effect=[[], [{"label": "fridge"}]]) as visible, \
             mock.patch("orbit_ros.nao.humanoid.time.sleep"):
            result = s.wait_for_object("fridge", timeout_seconds=1)

        self.assertEqual(result["status"], "ok")
        self.assertEqual(visible.call_count, 2)

    def test_wait_for_object_waits_until_its_timeout(self):
        s = session("living_room", sim="fake", memory=False)
        clock = [0.0]

        def sleep(seconds):
            clock[0] += seconds

        with mock.patch.object(s, "visible_items", return_value=[]), \
             mock.patch("orbit_ros.nao.humanoid.time.monotonic", side_effect=lambda: clock[0]), \
             mock.patch("orbit_ros.nao.humanoid.time.sleep", side_effect=sleep):
            result = s.wait_for_object("fridge", timeout_seconds=1)

        self.assertEqual(result["status"], "failed")
        self.assertAlmostEqual(result["data"]["elapsed_seconds"], 1.0)

    def test_safe_patrol_repeats_and_returns_each_round(self):
        s = session("living_room", sim="fake", memory=False)
        round_result = {"status": "ok", "data": {
            "visited": ["kitchen"], "observations": [{"room": "kitchen"}],
            "returned_to_start": True, "failures": [], "pose": s._pose(),
        }}
        with mock.patch.object(s, "_t_patrol_rooms", return_value=round_result) as patrol:
            result = s.safe_patrol(["kitchen"], rounds=3)

        self.assertEqual(patrol.call_count, 3)
        self.assertTrue(all(call.kwargs["stop_at_start"] for call in patrol.call_args_list))
        self.assertEqual(result["data"]["rounds_completed"], 3)
        self.assertEqual(result["data"]["visited"], ["kitchen"] * 3)

    def test_safe_patrol_stops_after_a_failed_round(self):
        s = session("living_room", sim="fake", memory=False)
        round_result = {"status": "failed", "data": {
            "visited": [], "observations": [], "returned_to_start": False,
            "failures": [{"room": "kitchen", "message": "blocked"}], "pose": s._pose(),
        }}
        with mock.patch.object(s, "_t_patrol_rooms", return_value=round_result) as patrol:
            result = s.safe_patrol(["kitchen"], rounds=3)

        self.assertEqual(patrol.call_count, 1)
        self.assertEqual(result["status"], "failed")
        self.assertEqual(result["data"]["failures"][0]["round"], 1)

    def test_webots_motion_parser_reuses_starred_joint_angles(self):
        class Supervisor:
            def getDevice(self, name): return name
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "HandWave.motion")
            with open(path, "w", encoding="utf-8") as f:
                f.write("#WEBOTS_MOTION,V1.0,JointA,JointB\n"
                        "00:00:000,Pose1,-1.5,0.2\n"
                        "00:00:040,Pose2,*,0.3\n"
                        "00:00:080,Pose3,-1.4,*\n")
            nao = object.__new__(WebotsNao); nao.motion_dir = d; nao.sup = Supervisor()
            motors, rows = nao._load_motion("wave")
        self.assertEqual(motors, ["JointA", "JointB"])
        self.assertEqual(rows, [(0, [-1.5, 0.2]), (40, [-1.5, 0.3]), (80, [-1.4, 0.3])])

    def test_webots_motion_parser_rejects_star_before_first_joint_value(self):
        class Supervisor:
            def getDevice(self, name): return name
        with tempfile.TemporaryDirectory() as d:
            with open(os.path.join(d, "HandWave.motion"), "w", encoding="utf-8") as f:
                f.write("#WEBOTS_MOTION,V1.0,JointA\n00:00:000,Pose1,*\n")
            nao = object.__new__(WebotsNao); nao.motion_dir = d; nao.sup = Supervisor()
            with self.assertRaisesRegex(RuntimeError, "repeats an angle before defining one"):
                nao._load_motion("wave")

    def test_webots_brush_mode_refreshes_proto_node_and_keeps_it_with_nao(self):
        class VectorField:
            def __init__(self, value): self.value = value
            def setSFVec3f(self, value): self.value = value
            def setSFRotation(self, value): self.value = value

        class Brush:
            def __init__(self, supervisor, mode):
                self.fields = {"mode": ModeField(supervisor), "translation": VectorField([0, 0, 0]),
                               "rotation": VectorField([0, 0, 1, 0])}
                self.fields["mode"].value = mode
            def getField(self, name): return self.fields.get(name)
            def getPosition(self): return self.fields["translation"].value

        class ModeField:
            def __init__(self, supervisor): self.supervisor, self.value = supervisor, "vacuum"
            def getSFString(self): return self.value
            def setSFString(self, value):
                self.supervisor.brush = Brush(self.supervisor, value)
                self.value = value

        class Supervisor:
            def __init__(self): self.brush = Brush(self, "vacuum")
            def getFromDef(self, name): return self.brush
            def step(self, timestep): return 0

        class Robot:
            def getPosition(self): return [4.8, 3.1, 0.334]
            def getOrientation(self): return [-1, 0, 0, 0, -1, 0, 0, 0, 1]

        nao = object.__new__(WebotsNao)
        nao.sup, nao.node, nao.dt = Supervisor(), Robot(), 20
        nao.brush = nao.sup.brush
        nao.brush_mode_field = nao.brush.getField("mode")
        nao.brush_mode = "vacuum"
        nao.set_brush_mode("mop")
        self.assertIs(nao.brush, nao.sup.brush)
        self.assertEqual(nao.brush_mode, "mop")
        position = nao.brush.getPosition()
        self.assertAlmostEqual(position[0], 4.48)
        self.assertAlmostEqual(position[1], 3.1)
        self.assertEqual(position[2], 0.0005)

    def test_go_to_every_room_and_object_never_bypasses_guard(self):
        targets = [("go_to_room", {"room": r}) for r in house.ROOMS] + [("go_to_object", {"name": n}) for n in sorted({i["label"] for i in house.ITEMS})]
        for start in house.ROOMS:
            for tool, args in targets:
                nao = SpyNao(self); s = HumanoidSession(log_dir=False, backend=nao); s.load_scene(start); nao.session = s
                r = s.robot_call(tool, args)
                self.assertEqual(r["status"], "ok", (start, tool, args, r["message"]))
                if tool == "go_to_room": self.assertEqual(s._pose()["room"], args["room"])

    def test_bedroom_route_from_near_armchair_uses_guarded_steering(self):
        nao = SpyNao(self); s = HumanoidSession(log_dir=False, backend=nao)
        s.load_scene("living_room"); nao.session = s
        nao.set_pose(4.910, 0.840, 68.5)
        result = s.robot_call("go_to_room", {"room": "bedroom"})
        self.assertEqual(result["status"], "ok", result["message"])
        self.assertEqual(result["data"]["room"], "bedroom")

    def test_go_to_object_ends_next_to_and_facing_it(self):
        s = session("living_room"); r = s.robot_call("go_to_object", {"name": "fridge"})
        self.assertEqual(r["status"], "ok"); p = r["data"]
        fridge = [i for i in house.ITEMS if i["label"] == "fridge"][0]
        import math
        self.assertLess(math.hypot(p["x"] - fridge["x"], p["y"] - fridge["y"]), 1.6)
        b = (math.degrees(math.atan2(fridge["y"] - p["y"], fridge["x"] - p["x"])) - p["yaw_deg"] + 180) % 360 - 180
        self.assertLessEqual(abs(b), 10.5)

    def test_greet_uses_guarded_hand_wave(self):
        nao = SpyNao(self); s = HumanoidSession(log_dir=False, backend=nao); s.load_scene("living_room"); nao.session = s
        r = s.robot_call("greet", {})
        self.assertEqual(r["status"], "ok")
        self.assertEqual(nao.played, ["wave"])

    def test_turn_to_object_faces_item_without_walking(self):
        nao = SpyNao(self); s = HumanoidSession(log_dir=False, backend=nao); s.load_scene("living_room"); nao.session = s
        start = (nao.x, nao.y)
        tv = next(item for item in house.ITEMS if item["label"] == "television")
        r = s.robot_call("turn_to_object", {"name": "television"})
        bearing = (math.degrees(math.atan2(tv["y"] - nao.y, tv["x"] - nao.x)) - nao.yaw + 180) % 360 - 180
        self.assertEqual(r["status"], "ok", r["message"])
        self.assertEqual((nao.x, nao.y), start)
        self.assertLessEqual(abs(bearing), 18)
        self.assertTrue(s._verify(s.last_task)["passed"])

    def test_join_tv_watching_safely_positions_nao_and_faces_the_screen(self):
        nao = SpyNao(self); s = HumanoidSession(log_dir=False, backend=nao); s.load_scene("living_room"); nao.session = s
        r = s.robot_call("join_tv_watching", {})
        tv = next(item for item in house.ITEMS if item["label"] == "television")
        self.assertEqual(r["status"], "ok", r["message"])
        self.assertLess(math.hypot(nao.x - 1.6, nao.y - 1.65), 0.3)
        bearing = (math.degrees(math.atan2(tv["y"] - nao.y, tv["x"] - nao.x)) - nao.yaw + 180) % 360 - 180
        self.assertLessEqual(abs(bearing), 10.5)

    def test_tour_house_visits_all_rooms_and_returns_to_start(self):
        nao = SpyNao(self); s = HumanoidSession(log_dir=False, backend=nao); s.load_scene("living_room"); nao.session = s
        r = s.robot_call("tour_house", {"finish": "start"})
        self.assertEqual(r["status"], "ok", r["message"])
        self.assertEqual(set(r["data"]["visited"]), set(house.ROOMS))
        self.assertEqual(r["data"]["pose"]["room"], "living_room")
        self.assertLess(math.hypot(nao.x - s.start_pose[0], nao.y - s.start_pose[1]), 0.6)
        self.assertTrue(s.robot_call("verify_task", {})["data"]["passed"])

    def test_clean_room_navigates_sweeps_and_reports_measured_coverage(self):
        s = session("living_room")
        r = s.robot_call("clean_room", {"room": "kitchen", "pattern": "quick", "mode": "mop"})
        self.assertEqual(r["status"], "ok", r["message"])
        self.assertEqual(s._pose()["room"], "kitchen")
        self.assertEqual(s.nao.brush_mode, "mop")
        self.assertEqual(s.cleaning["mode"], "mop")
        self.assertIn("kitchen", s.clean_status()["rooms"])
        self.assertIn("coverage", r["data"])
        self.assertTrue(s._verify(s.last_task)["passed"])

    def test_clean_switches_between_physical_vacuum_and_mop_modes(self):
        s = session()
        vacuum = s.robot_call("clean", {"mode": "vacuum"})
        self.assertEqual(vacuum["status"], "ok")
        self.assertIn("vacuum brush", vacuum["message"])
        self.assertEqual(s.nao.brush_mode, "vacuum")
        self.assertEqual(s.nao.played, [])
        mop = s.robot_call("clean", {"mode": "mop"})
        self.assertEqual(mop["status"], "ok")
        self.assertIn("mop brush", mop["message"])
        self.assertEqual(s.nao.brush_mode, "mop")
        self.assertEqual(s.clean_status()["mode"], "mop")
        self.assertEqual(s.nao.played, [])

    def test_run_plan_keeps_cleaning_inactive_when_room_is_already_swept(self):
        s = session()
        s.cleaning["swept"] = ["living_room"]
        node = s._node(1, {"room": "living_room", "do": "clean"}, "quick", s._pose())
        result = s._do_step(node)
        self.assertEqual(result["status"], "ok")
        self.assertFalse(s.clean_status()["active"])

    def test_clean_room_refuses_while_paused_without_moving(self):
        s = session("living_room")
        s.robot_call("pause_cleaning", {})
        before = s.nao.pose()
        r = s.robot_call("clean_room", {"room": "kitchen"})
        self.assertEqual(r["status"], "rejected")
        self.assertEqual(s.nao.pose(), before)

    def test_clean_room_repeats_quick_sweep_when_full_coverage_is_requested(self):
        s = session("kitchen")
        s.cleaning.setdefault("swept", []).append("kitchen")
        calls = []
        s._t_go_to_room = lambda room: {"status": "ok", "message": "already in room"}
        s._sweep_room = lambda room, pattern: calls.append((room, pattern))
        r = s.robot_call("clean_room", {"room": "kitchen", "pattern": "full"})
        self.assertEqual(r["status"], "failed")
        self.assertEqual(calls, [("kitchen", "full")])

    def test_rejected_and_vetoed_do_not_move(self):
        s = session("bedroom"); s.nao.set_pose(7.0, 1.9, 0)                     # facing the bed
        statuses = [s.robot_call("walk_forward", {"steps": 1})["status"] for _ in range(6)]
        self.assertIn("vetoed", statuses); self.assertEqual(statuses[-1], "vetoed")
        p0, n0 = s.nao.pose(), len(s.nao.played)
        self.assertEqual(s.robot_call("walk_forward", {"steps": 9})["status"], "rejected")
        self.assertEqual(s.robot_call("go_to", {"x": 20, "y": 3})["status"], "rejected")
        r = s.robot_call("walk_forward", {"steps": 3}); self.assertEqual(r["status"], "vetoed"); self.assertIn("bed", r["message"])
        self.assertEqual((s.nao.pose(), len(s.nao.played)), (p0, n0))
        bed = [i for i in house.ITEMS if i["label"] == "bed"][0]
        self.assertGreaterEqual(bed["x"] - bed["sx"] / 2 - p0[0], 0.3 - 1e-9)     # never closer than the guard's clearance

    def test_guard_lets_a_robot_that_is_too_close_back_away(self):
        g, room, obs = HumanoidGuard(), (house.W, house.H), house.obstacles()
        self.assertIsNotNone(g.check("forward", (7.75, 1.9, 0), room, obs, []))   # 0.07 m from the bed: closer is refused
        self.assertIsNone(g.check("backward", (7.75, 1.9, 0), room, obs, []))     # getting clear is allowed
        self.assertIsNone(g.check("forward", (7.75, 1.9, 180), room, obs, []))

    def test_no_go_zone_is_respected(self):
        s = session("living_room"); s.set_no_go_zone(5.0, 4.1, 0.5)          # in front of the kitchen door
        r = s.robot_call("go_to_room", {"room": "kitchen"})
        self.assertEqual(r["status"], "rejected"); self.assertIn("no safe path", r["message"])
        with self.assertRaises(ValueError): s.set_no_go_zone(1, 1, 10)

    def test_unknown_obstacle_is_bumped_and_avoided(self):
        box = {"label": "box", "x": 4.65, "y": 6.0, "sx": 0.3, "sy": 0.3}         # in the kitchen, not on the map
        nao = SpyNao(self, extra_obstacles=[box]); s = HumanoidSession(log_dir=False, backend=nao); s.load_scene("kitchen"); nao.session = s
        s.nao.set_pose(3.9, 5.2, 40)
        r = s.robot_call("go_to", {"x": 5.4, "y": 6.8})
        self.assertEqual(r["status"], "ok", r["message"]); self.assertTrue(s.bumps or s.sonar_obs)
        self.assertTrue(all(abs(b["x"] - 4.65) < 0.5 and abs(b["y"] - 6.0) < 0.5 for b in s.bumps + s.sonar_obs))

    def test_fall_and_stand_up(self):
        s = session(); s.nao.fall_on = {"forward"}
        r = s.robot_call("walk_forward", {"steps": 1}); self.assertEqual(r["status"], "failed"); self.assertIn("fell", r["message"])
        self.assertEqual(s.robot_call("wave", {})["status"], "rejected")
        s.nao.fall_on = set()
        self.assertEqual(s.robot_call("stand_up", {})["status"], "ok"); self.assertEqual(s.robot_call("wave", {})["status"], "ok")

    def test_stop_latches_until_load_scene(self):
        s = session(); s.robot_call("stop_robot", {})
        for t, a in (("walk_forward", {"steps": 1}), ("go_to_room", {"room": "kitchen"}), ("wave", {})): self.assertEqual(s.robot_call(t, a)["status"], "rejected")
        s.load_scene("kitchen"); self.assertEqual(s.robot_call("wave", {})["status"], "ok")

    def test_call_budget(self):
        s = session(max_calls=3)
        for _ in range(3): self.assertEqual(s.robot_call("get_pose", {})["status"], "ok")
        self.assertEqual(s.robot_call("get_pose", {})["status"], "rejected")

    def test_describe_view_hides_items_behind_walls(self):
        s = session("living_room"); s.nao.set_pose(3.0, 2.8, 90)                # facing north, the kitchen behind the wall
        seen = {o["label"] for o in s.robot_call("describe_view", {})["data"]}
        self.assertIn("TV stand", seen); self.assertNotIn("kitchen counter", seen)

    def test_map_shows_walls_robot_and_zones(self):
        s = session(); s.set_no_go_zone(1.5, 3.5, 0.4); m = s.believed_map()["map"].splitlines()
        self.assertEqual(len(m), 32); self.assertTrue(all(len(r) == 40 for r in m))
        self.assertEqual(set(m[0]), {"|"}); self.assertIn("<", "".join(m)); self.assertIn("X", "".join(m)); self.assertIn("#", "".join(m))

    def test_look_without_webots_is_a_clear_failure(self):
        r = session().robot_call("look", {}); self.assertEqual(r["status"], "failed"); self.assertIn("Webots", r["message"])

class TestMcp(unittest.TestCase):
    def call(self, srv, name, args=None):
        return srv.handle({"jsonrpc": "2.0", "id": 1, "method": "tools/call", "params": {"name": name, "arguments": args or {}}})["result"]

    def test_tool_list_and_schemas(self):
        srv = HumanoidMcpServer(session(), "test")
        tools = {t["name"]: t for t in srv.tool_defs()}
        for t in HUMANOID_TOOLS: self.assertIn(t, tools)
        for t in ("house_info", "load_scene", "list_scenes", "set_no_go_zone", "get_map"): self.assertIn(t, tools)
        for name in ("walk_forward", "walk_backward", "clean_direction"):
            self.assertEqual(tools[name]["inputSchema"]["properties"]["steps"]["type"], "integer")
        for name in ("plan_tasks", "run_plan"):
            self.assertEqual(tools[name]["inputSchema"]["properties"]["steps"]["type"], "array")
        for name in ("plan_and_execute", "execute_plan", "preview_task"):
            self.assertIn("provider", tools[name]["inputSchema"]["properties"])
            self.assertIn("model", tools[name]["inputSchema"]["properties"])
        self.assertEqual(set(tools["go_to_room"]["inputSchema"]["properties"]["room"]["enum"]), set(house.ROOMS))
        self.assertIn("fridge", tools["go_to_object"]["inputSchema"]["properties"]["name"]["enum"])
        self.assertNotIn("resident", tools["go_to_object"]["inputSchema"]["properties"]["name"]["enum"])
        self.assertIn("turn_to_object", tools)
        self.assertEqual(tools["load_scene"]["inputSchema"]["properties"]["scene"]["enum"], sorted(house.ROOMS))
        self.assertEqual(set(tools["tour_house"]["inputSchema"]["properties"]["finish"]["enum"]), {"stay", "start"})
        self.assertEqual(set(tools["clean_room"]["inputSchema"]["properties"]["room"]["enum"]), set(house.ROOMS))
        self.assertIn("greet", tools)
        self.assertNotIn("greet_resident", tools)
        self.assertIn("join_tv_watching", tools)
        for name in ("go_to", "look_at_point"):
            for axis in ("x", "y"):
                self.assertEqual(tools[name]["inputSchema"]["properties"][axis]["type"], "number")
        self.assertEqual([o["type"] for o in tools["patrol_rooms"]["inputSchema"]["properties"]["rooms"]["oneOf"]], ["string", "array"])
        self.assertNotIn("rooms", tools["patrol_rooms"]["inputSchema"]["required"])
        self.assertEqual(tools["patrol_rooms"]["inputSchema"]["properties"]["stop_at_start"]["type"], "boolean")

    def test_meta_tool_uses_provider_and_model_overrides(self):
        srv = HumanoidMcpServer(session(), "test")
        client = mock.Mock()
        client.available.return_value = False
        with mock.patch("orbit_ros.metatool.llm_io.LlmClient", return_value=client) as llm_client:
            srv.call_tool("preview_task", {
                "instruction": "go to the kitchen", "provider": "groq", "model": "test-model"})
        llm_client.assert_called_once_with(provider="groq", model="test-model")

    def test_calls_and_errors(self):
        srv = HumanoidMcpServer(session(), "test")
        r = self.call(srv, "go_to_room", {"room": "bathroom"}); self.assertFalse(r["isError"])
        self.assertEqual(json.loads(r["content"][0]["text"])["data"]["room"], "bathroom")
        self.assertTrue(self.call(srv, "walk_forward", {"steps": 0})["isError"])
        self.assertTrue(self.call(srv, "load_scene", {"scene": "garage"})["isError"])
        info = json.loads(self.call(srv, "house_info")["content"][0]["text"]); self.assertEqual(len(info["items"]), len(house.ITEMS))

    def test_wait_for_object_and_resume_task_report_errors_to_mcp(self):
        s = session()
        srv = HumanoidMcpServer(s, "test")
        for status in ("failed", "rejected", "ok"):
            with self.subTest(status=status), mock.patch.object(
                    s, "wait_for_object", return_value={"status": status}):
                result = self.call(srv, "wait_for_object", {"name": "fridge", "timeout_seconds": 1})
                self.assertEqual(result["isError"], status != "ok")
        self.assertTrue(self.call(srv, "resume_task")["isError"])
        self.call(srv, "cancel_task")
        self.assertFalse(self.call(srv, "resume_task")["isError"])

    def test_session_tools_reject_malformed_inputs(self):
        srv = HumanoidMcpServer(session(), "test")
        bad = (("set_no_go_zone", {"x": 99, "y": 3}), ("set_no_go_zone", {"x": 4, "y": -1}),
               ("recall_memory", {"limit": 0}), ("recall_memory", {"limit": 21}), ("recall_memory", {"limit": True}),
               ("task_memory", {"limit": 11}), ("task_memory", {"instruction": 5}),
               ("benchmark_compare", {"paths": "x"}), ("benchmark_compare", {"paths": ["no_such_dir"]}),
               ("generate_research_report", {"title": "T", "sections": "x"}),
               ("coordinate_agents", {}), ("coordinate_agents", {"instruction": "go", "execute": "yes"}),
               ("validate_plan", {"plan": "x"}), ("execute_plan", {"plan": "x"}), ("camera", {"mode": "bogus"}))
        for name, args in bad:
            with self.subTest(name=name, args=args):
                self.assertTrue(self.call(srv, name, args)["isError"])
        self.assertFalse(self.call(srv, "recall_memory", {"limit": 20})["isError"])
        self.assertFalse(self.call(srv, "set_no_go_zone", {"x": 10, "y": 8})["isError"])

    def test_image_content(self):
        class CamNao(FakeNao):
            def camera_png(self): return b"\x89PNG\r\n\x1a\nfake"
        s = HumanoidSession(log_dir=False, backend=CamNao()); s.load_scene("living_room")
        r = self.call(HumanoidMcpServer(s, "test"), "look")
        self.assertFalse(r["isError"]); self.assertEqual(r["content"][1]["type"], "image"); self.assertEqual(r["content"][1]["mimeType"], "image/png")
        self.assertNotIn("_image", r["content"][0]["text"])

    def test_selftest_subprocess(self):
        p = subprocess.run([sys.executable, SERVER, "--selftest", "--robot", "nao", "--sim", "fake", "--log-dir", tempfile.mkdtemp(prefix="orbit_nao_")],
                           capture_output=True, text=True, timeout=300, cwd=ROOT)
        self.assertEqual(p.returncode, 0, p.stdout[-3000:] + p.stderr[-3000:]); self.assertIn("SELF-TEST PASSED", p.stdout)

    def test_bad_robot_sim_combination(self):
        p = subprocess.run([sys.executable, SERVER, "--robot", "nao", "--sim", "world2d", "--print-config"], capture_output=True, text=True, timeout=60, cwd=ROOT)
        self.assertNotEqual(p.returncode, 0); self.assertIn("--sim fake or --sim webots", p.stderr)

    def test_print_config_nao(self):
        p = subprocess.run([sys.executable, SERVER, "--robot", "nao", "--print-config"], capture_output=True, text=True, timeout=60, cwd=ROOT)
        self.assertEqual(p.returncode, 0, p.stderr); self.assertIn("orbit-nao-webots", json.loads(p.stdout)["mcpServers"])

    def test_vscode_config_has_nao(self):
        with open(os.path.join(ROOT, ".vscode", "mcp.json"), encoding="utf-8") as f: servers = json.load(f)["servers"]
        self.assertEqual(set(servers), {"orbit-nao-webots"})
        srv = servers["orbit-nao-webots"]
        self.assertEqual(srv["command"], "powershell.exe")
        self.assertIn("START_STOP_ORBIT.ps1", " ".join(srv["args"]))


class TestConnectionStatus(unittest.TestCase):
    """v0.16.5 diagnostic tool: reports the direct-1235 transport and simulator health, read-only."""
    def test_reports_direct_transport_and_no_1240(self):
        s = HumanoidSession(sim="fake", log_dir=False)
        cs = s.connection_status()
        self.assertEqual(cs["transport"], "in-process (direct)")
        self.assertFalse(cs["uses_port_1240"])
        self.assertEqual(cs["simulator"], "fake")
        self.assertEqual(cs["call_budget"]["remaining"], cs["call_budget"]["max"])

    def test_not_connected_before_first_call_then_connected(self):
        s = HumanoidSession(sim="fake", log_dir=False)
        self.assertFalse(s.connection_status()["connected"])    # no backend built yet; must not force a connection
        self.assertIsNone(s._backend)
        s.load_scene("kitchen")                                  # builds the backend
        cs = s.connection_status()
        self.assertTrue(cs["connected"]); self.assertEqual(cs["backend"], "fake"); self.assertTrue(cs["ready"])

    def test_webots_connection_loss_latches_process_restart(self):
        s = HumanoidSession(sim="webots", log_dir=False, memory=False)
        with mock.patch("orbit_ros.nao.humanoid.WebotsNao") as constructor:
            s._require_process_restart("simulator ended")
        constructor.assert_not_called()
        self.assertTrue(s.restart_required)
        self.assertEqual(s.connection_state, "RESTART_REQUIRED")

    def test_attach_existing_preserves_pose_and_latches_motion_until_load_scene(self):
        backend = FakeNao()
        backend.set_pose(3.2, 2.4, 90)
        s = HumanoidSession(sim="webots", backend=backend, attach_existing=True, log_dir=False, memory=False)
        with mock.patch.object(s, "_controller_owner_pid", return_value=None):
            pose = s.robot_call("get_pose", {})
            recovery_status = s.connection_status()
        self.assertEqual(pose["status"], "ok")
        self.assertEqual((pose["data"]["x"], pose["data"]["y"]), (3.2, 2.4))
        self.assertTrue(s.stopped)
        self.assertEqual(s.connection_state, "RECOVERY_ATTACHED")
        self.assertTrue(recovery_status["recovery_mode"])
        with mock.patch.object(s, "_controller_owner_pid", return_value=None):
            self.assertEqual(s.robot_call("walk_forward", {"steps": 1})["status"], "rejected")
        self.assertEqual(backend.pose()[:3], (3.2, 2.4, 90))
        s.load_scene("bedroom")
        self.assertFalse(s.stopped)

    def test_webots_disconnect_does_not_retry_pending_motion(self):
        backend = FakeNao()
        def disconnected(*_args, **_kwargs):
            raise RuntimeError("Webots simulation ended")
        backend.pose = disconnected
        s = HumanoidSession(sim="webots", backend=backend, log_dir=False, memory=object())
        s.scene = "living_room"
        with mock.patch.object(s, "_controller_owner_pid", return_value=None), \
             mock.patch("orbit_ros.nao.humanoid.WebotsNao") as constructor:
            result = s.robot_call("walk_forward", {"steps": 1})
        self.assertEqual(result["status"], "error")
        self.assertFalse(result["retry_safe"])
        self.assertTrue(result["recovery_required"])
        self.assertIn("fresh MCP process", result["message"])
        constructor.assert_not_called()
        self.assertTrue(s.restart_required)

    def test_webots_url_reported_without_connecting(self):
        # sim=webots but we never call the robot, so no Webots is contacted; the controller endpoint is still reported.
        s = HumanoidSession(sim="webots", log_dir=False)
        cs = s.connection_status()
        self.assertEqual(cs["controller_port"], 1235)
        self.assertIn("1235", cs["controller_url"]); self.assertFalse(cs["uses_port_1240"])
        self.assertFalse(cs["connected"])                        # backend not built, so not connected
        self.assertIsNone(s._backend)                            # a status read must never trigger a Webots connection

    def test_webots_owner_change_invalidates_backend_before_next_call(self):
        s = HumanoidSession(sim="webots", log_dir=False, memory=False)
        s._backend = mock.Mock(name="stale_webots")
        s._webots_owner_pid = 101
        with mock.patch.object(s, "_controller_owner_pid", return_value=202):
            s._refresh_webots_owner()
        self.assertIsNone(s._backend)
        self.assertEqual(s.connection_state, "RESTART_REQUIRED")
        self.assertTrue(s.restart_required)

    def test_webots_owner_lookup_unresolved_does_not_latch_restart(self):
        s = HumanoidSession(sim="webots", log_dir=False, memory=False)
        s._backend = mock.Mock(name="stale_webots")
        s._webots_owner_pid = 101
        with mock.patch.object(s, "_controller_owner_pid", return_value=None):
            s._refresh_webots_owner()
        self.assertIsNotNone(s._backend)
        self.assertFalse(s.restart_required)

    def test_connection_status_invalidates_stale_webots_backend_before_probe(self):
        s = HumanoidSession(sim="webots", log_dir=False, memory=False)
        s._backend = mock.Mock(name="stale_webots")
        s._backend.name = "webots"
        s._webots_owner_pid = 101
        with mock.patch.object(s, "_controller_owner_pid", return_value=202):
            status = s.connection_status()
        self.assertFalse(status["connected"])
        self.assertIsNone(status["backend"])
        self.assertEqual(status["connection_state"], "RESTART_REQUIRED")
        self.assertTrue(status["recovery_required"])

    def test_advertised_as_a_session_tool_over_mcp(self):
        s = session("living_room", sim="fake")
        defs = HumanoidMcpServer(s, "test").tool_defs()
        names = {d["name"] for d in defs}
        self.assertIn("connection_status", names)
        self.assertIn("system_diagnostics", names)
        self.assertIn("patrol_rooms", names)
        self.assertIn("search_arxiv", names)
        self.assertIn("search_crossref", names)
        self.assertIn("generate_research_report", names)
        for name in ("get_robot_health", "follow_object", "wait_for_object", "speak_status",
                     "start_task", "get_task_status", "cancel_task", "resume_task", "capture_evidence", "export_session_report",
                     "mark_landmark", "safe_patrol", "human_await", "robot_diagnostics",
                     "relocalize_robot", "benchmark_compare", "task_certificate", "spatial_evidence", "replay_export"):
            self.assertIn(name, names)
        for name in ("look_at_point", "room_snapshot", "search_visible_object", "safe_home", "motion_stop_status"):
            self.assertIn(name, names)
        self.assertIn("coordinate_agents", names)
        self.assertIn("get_scene_graph", names)
        self.assertIn("validate_evidence", names)
        payload, is_error = HumanoidMcpServer(s, "test").call_tool("connection_status", {})
        self.assertFalse(is_error)
        self.assertEqual(payload["transport"], "in-process (direct)")

    def test_coordinate_agents_optional_execution_is_guarded(self):
        s = session()
        payload, is_error = HumanoidMcpServer(s, "test").call_tool(
            "coordinate_agents", {"instruction": "go to the kitchen", "execute": True})
        self.assertFalse(is_error)
        self.assertTrue(payload["execute_requested"])
        self.assertEqual(payload["agents"]["execution"]["status"], "ok")

    def test_scene_graph_is_structured_and_honest(self):
        s = session("living_room", sim="fake")
        graph = s.scene_graph(include_memory=False)
        self.assertEqual(graph["schema"], "orbit.scene_graph/v1")
        self.assertIn("observed", graph)
        self.assertIn("inferred", graph)
        self.assertIn("unknown", graph)
        self.assertEqual(graph["unknown"]["object_classifier"], "not implemented")
        self.assertIn("room", graph["observed"])
        self.assertGreater(len(graph["nodes"]), 0)
        self.assertGreater(len(graph["edges"]), 0)
        self.assertIn("no image classification", graph["perception"])


class TestConnectionLoss(unittest.TestCase):
    """v0.16.5 reliability: a lost backend connection becomes a clean, logged {status:error}, never an exception out of robot_call,
    and must not break unrelated read-only MCP functionality. Reproduces the Webots 'simulation ended' disconnect without a real Webots."""
    @staticmethod
    def _kill_backend(s):
        b = s.nao
        def dead(*a, **k): raise RuntimeError("Webots simulation ended")
        b.step = dead; b.pose = dead     # a dropped extern controller: even pose reads fail
        return b

    def test_motion_call_during_loss_returns_error_not_raise(self):
        s = session("living_room", sim="fake")
        self._kill_backend(s)
        r = s.robot_call("walk_forward", {"steps": 1})     # must not raise
        self.assertEqual(r["status"], "error")
        self.assertIn("connection was lost", r["message"])
        self.assertEqual(s.calls["error"], 1)              # the failure was counted via _finish, not skipped

    def test_read_call_during_loss_returns_error_not_raise(self):
        s = session("living_room", sim="fake")
        self._kill_backend(s)
        self.assertEqual(s.robot_call("get_pose", {})["status"], "error")

    def test_connection_status_during_loss_is_graceful_and_never_1240(self):
        # The FAKE backend has no real link to lose, so it stays connected=True by design; the Webots-only disconnect probe
        # (sup.getSelf()) reporting connected=False is covered by the live Webots fault test (see benchmarks/reports/RELIABILITY_REPORT.md).
        # What must hold for every backend: connection_status never raises and never claims port 1240.
        s = session("living_room", sim="fake")
        self._kill_backend(s)
        cs = s.connection_status()                         # must not raise
        self.assertFalse(cs["uses_port_1240"])
        self.assertEqual(cs["transport"], "in-process (direct)")

    def test_unrelated_readonly_mcp_survives_loss(self):
        s = session("living_room", sim="fake")
        self._kill_backend(s)
        self.assertIn("rooms", s.house_info())             # static session info keeps working

    def test_stop_latch_survives_a_loss(self):
        # Safety invariant: stop_robot latches; a connection loss must not silently clear it.
        s = session("living_room", sim="fake")
        s.robot_call("stop_robot", {})
        self._kill_backend(s)
        r = s.robot_call("walk_forward", {"steps": 1})
        self.assertEqual(r["status"], "rejected")          # stop-latch rejects before any backend access
        self.assertIn("stopped", r["message"])


class TestMalformedToolArgs(unittest.TestCase):
    """Phase 9 regression: a tool call with malformed arguments (e.g. an LLM emitting an extra/empty key) must be turned
    into a clean {status:error} tool result by the MCP dispatch, never an uncaught TypeError. Mirrors the production
    HumanoidMcpServer._dispatch path that orbit_chat and the Phase 9 runner rely on."""
    def _server(self):
        s = HumanoidSession(sim="fake", log_dir=False, memory=False); s.load_scene("living_room")
        return HumanoidMcpServer(s, "test")

    def test_extra_empty_key_becomes_tool_error_not_exception(self):
        srv = self._server()
        resp = srv.handle({"jsonrpc": "2.0", "id": 1, "method": "tools/call",
                           "params": {"name": "join_tv_watching", "arguments": {"": "x"}}})
        self.assertIn("result", resp)                       # dispatch returned a normal result, did not raise
        self.assertTrue(resp["result"]["isError"])
        payload = json.loads(resp["result"]["content"][0]["text"])
        self.assertEqual(payload["status"], "error")

    def test_wrong_type_argument_becomes_tool_error(self):
        srv = self._server()
        resp = srv.handle({"jsonrpc": "2.0", "id": 2, "method": "tools/call",
                           "params": {"name": "go_to", "arguments": {"x": "not-a-number", "y": 3}}})
        self.assertIn("result", resp)
        self.assertTrue(resp["result"]["isError"])          # rejected by argument validation, no crash


class TestAsyncHumanoidTasks(unittest.TestCase):
    def test_cancel_task_latches_motion_and_resume_clears_it(self):
        s = session()
        s.last_task = {"tool": "walk_forward", "args": {"steps": 1}}
        cancelled = s.cancel_task()
        self.assertEqual(cancelled["status"], "ok")
        self.assertTrue(s.stopped)
        self.assertEqual(s._motion("forward")["status"], "cancelled")
        resumed = s.resume_task()
        self.assertEqual(resumed["status"], "ok")
        self.assertFalse(s.stopped)

    def test_async_task_reports_progress_blocks_competing_calls_and_cancels(self):
        s = session()
        server = HumanoidMcpServer(s, "test")
        started, release = threading.Event(), threading.Event()

        calls = []

        def wait_for_cancel(tool, args):
            calls.append((tool, args))
            started.set()
            s._task_progress_callback({"phase": "motion", "motion": "forward",
                                       "pose": {"x": 1.0, "y": 2.0, "yaw_deg": 0.0}})
            release.wait(2)
            return {"status": "cancelled" if s.stopped else "ok", "tool": tool, "arguments": args}

        s.robot_call = wait_for_cancel
        accepted, is_error = server.call_tool("start_task", {"tool": "go_to_room", "arguments": {"room": "kitchen"}})
        self.assertFalse(is_error)
        self.assertEqual(accepted["status"], "accepted")
        self.assertTrue(started.wait(1))

        status, is_error = server.call_tool("get_task_status", {"task_id": accepted["task_id"]})
        self.assertFalse(is_error)
        self.assertEqual(status["status"], "running")
        self.assertEqual(status["progress"]["pose"]["x"], 1.0)

        competing, is_error = server.call_tool(
            "start_task", {"tool": "walk_forward", "arguments": {"steps": 1}})
        self.assertTrue(is_error)
        self.assertEqual(competing["status"], "busy")
        blocked, is_error = server.call_tool("get_pose", {})
        self.assertTrue(is_error)
        self.assertEqual(blocked["status"], "busy")
        self.assertEqual(calls, [("go_to_room", {"room": "kitchen"})])

        cancellation, is_error = server.call_tool("cancel_task", {})
        self.assertFalse(is_error)
        self.assertEqual(cancellation["status"], "cancel_requested")
        self.assertTrue(s.stopped)
        release.set()
        server._task_threads[accepted["task_id"]].join(1)

        final, is_error = server.call_tool("get_task_status", {"task_id": accepted["task_id"]})
        self.assertFalse(is_error)
        self.assertEqual(final["status"], "cancelled")
        self.assertEqual(final["result"]["status"], "cancelled")

    def test_async_plan_and_execute_uses_task_lifecycle_without_external_provider(self):
        s = session()
        server = HumanoidMcpServer(s, "test")
        planned = []
        server._metatool = lambda name, args: planned.append((name, args)) or (
            {"status": "ok", "result": {"success": True}}, False)
        accepted, is_error = server.call_tool(
            "start_task", {"tool": "plan_and_execute", "arguments": {"instruction": "go to the kitchen"}})
        self.assertFalse(is_error)
        server._task_threads[accepted["task_id"]].join(1)
        final, is_error = server.call_tool("get_task_status", {"task_id": accepted["task_id"]})
        self.assertFalse(is_error)
        self.assertEqual(final["status"], "succeeded")
        self.assertEqual(planned, [("plan_and_execute", {"instruction": "go to the kitchen"})])

        rejected, is_error = server.call_tool("start_task", {"tool": "get_pose", "arguments": {}})
        self.assertTrue(is_error)
        self.assertEqual(rejected["status"], "rejected")

    def test_disconnect_error_is_not_hidden_by_cancel_request(self):
        s = session()
        server = HumanoidMcpServer(s, "test")
        started, release = threading.Event(), threading.Event()

        def disconnected_after_cancel(_tool, _args):
            started.set()
            release.wait(2)
            return {"status": "error", "message": "controller disconnected", "recovery_required": True}

        s.robot_call = disconnected_after_cancel
        accepted, is_error = server.call_tool(
            "start_task", {"tool": "go_to_room", "arguments": {"room": "kitchen"}})
        self.assertFalse(is_error)
        self.assertTrue(started.wait(1))
        server.call_tool("cancel_task", {})
        release.set()
        server._task_threads[accepted["task_id"]].join(1)

        final, is_error = server.call_tool("get_task_status", {"task_id": accepted["task_id"]})
        self.assertFalse(is_error)
        self.assertEqual(final["status"], "failed")
        self.assertEqual(final["result"]["message"], "controller disconnected")

    def test_cancellation_stops_after_the_current_motion_boundary(self):
        s = session()
        server = HumanoidMcpServer(s, "test")
        entered, release = threading.Event(), threading.Event()
        played = []
        original_play = s.nao.play

        def gated_play(motion):
            entered.set()
            release.wait(2)
            played.append(motion)
            original_play(motion)

        s.nao.play = gated_play
        accepted, is_error = server.call_tool(
            "start_task", {"tool": "walk_forward", "arguments": {"steps": 2}})
        self.assertFalse(is_error)
        self.assertTrue(entered.wait(1))
        cancellation, is_error = server.call_tool("cancel_task", {})
        self.assertFalse(is_error)
        self.assertEqual(cancellation["status"], "cancel_requested")
        release.set()
        server._task_threads[accepted["task_id"]].join(2)

        final, is_error = server.call_tool("get_task_status", {"task_id": accepted["task_id"]})
        self.assertFalse(is_error)
        self.assertEqual(final["status"], "cancelled")
        self.assertEqual(len(played), 1)
        self.assertEqual(final["progress"]["motions_completed"], 1)
        self.assertIn("pose", final["progress"])

if __name__ == "__main__": unittest.main()
