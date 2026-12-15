"""v0.16 NAO humanoid in the furnished house (orbit_ros/nao/house.py, orbit_ros/nao/humanoid.py, HumanoidMcpServer, orbit_mcp_server.py
--robot nao). Everything here runs without Webots, with the kinematic FakeNao."""
import json, math, os, subprocess, sys, tempfile, threading, unittest
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT)
from unittest import mock
from orbit_ros.nao.humanoid import (HUMANOID_TOOLS, JOINT_NAMES, REACH, SWEEP_SPACING, TURN_DEG, FakeNao, HumanoidGuard, HumanoidSession, WebotsNao, validate_humanoid_call)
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
            self.assertIn(f"position {house.W / 2:.3f} {house.H / 2:.3f} 24.000", part)
            self.assertEqual(part.count("Nao {"), 1)
            self.assertNotIn("ResidentSitting", part)
            self.assertIn('EXTERNPROTO "../protos/CleaningBrush.proto"', part)
            self.assertIn('EXTERNPROTO "../protos/OrbitPBRMaterial.proto"', part)
            self.assertIn("OrbitPBRMaterial {", part)
            self.assertNotIn('name "resident_', part)
            self.assertIn('mode "off"', part)
            self.assertIn('DEF NAO_CLEANING_BRUSH CleaningBrush', part)
            for k, it in enumerate(house.ITEMS): self.assertIn(f'name "{it["label"].replace(" ", "_")}_{k}"', part)
            for number, _, _, _ in house.TABLES: self.assertIn(f"DEF TABLE_NUMBER_{number} Pose", part)
            for p in {it["proto"] for it in house.ITEMS if it["proto"] and it["proto"] not in house.MODELLED}:
                self.assertIn(f'EXTERNPROTO "{house.PROTOS[p]}"', part)
            self.assertIn('name "frying_pan_', part); self.assertNotIn("Cookware {", part)      # the modelled pan, not the pot
        with open(os.path.join(ROOT, "webots", "protos", "OrbitPBRMaterial.proto"), encoding="utf-8") as f:
            self.assertIn("field SFFloat normalMapFactor 0.2", f.read())

    def test_house_lighting_is_warm_even_and_shadow_casting(self):
        from collections import Counter
        self.assertEqual(Counter(house.room_of(x, y) for x, y, _, _ in house.LIGHTS),
                         Counter(house.ROOMS.keys()))
        for _, _, color, intensity in house.LIGHTS:
            red, green, blue = map(float, color.split())
            self.assertGreaterEqual(intensity, 6.0)
            self.assertGreater(red, green)
            self.assertGreater(green, blue)
        # no shadowless fill may hang near a ceiling light: it fills in exactly that light's shadows and overexposes the
        # bulb (bedroom/bathroom before 6 Dec 2026, fix log #72)
        import math
        for fx, fy, _, _ in house.FILL_LIGHTS:
            for lx, ly, _, _ in house.LIGHTS:
                self.assertGreaterEqual(math.hypot(fx - lx, fy - ly), 1.0, (fx, fy, lx, ly))

        sys.path.insert(0, os.path.join(ROOT, "tools"))
        import make_house_world
        with open(make_house_world.OUT, encoding="utf-8") as f:
            shipped = f.read()
        for world in (make_house_world.house_world(), shipped):
            ceiling_lights = [line for line in world.splitlines() if line.startswith("CeilingLight {")]
            self.assertEqual(len(ceiling_lights), len(house.ROOMS))
            for line in ceiling_lights:
                self.assertGreaterEqual(float(line.split("pointLightIntensity ")[1].split()[0]), 6.0)
                self.assertIn("pointLightRadius 8", line)
                self.assertIn("pointLightCastShadows TRUE", line)
                # The proto's light sits inside its own bulb sphere; the fixture must not cast shadows.
                self.assertIn("castShadows FALSE", line)
            self.assertIn("pointLightIntensity 0.5 pointLightRadius 4 pointLightCastShadows TRUE", world)
            self.assertIn('luminosity 0.85', world)
            fills = [line for line in world.splitlines() if "DEF FILL_LIGHT_" in line]
            self.assertEqual(len(fills), len(house.FILL_LIGHTS))
            for line in fills:
                self.assertIn("castShadows FALSE", line)
            # Webots warns about any light whose attenuation is not purely quadratic, and about fields a node does not
            # have (IndexedFaceSet has no `solid`): the generated world must load without either warning
            import re
            for att in re.findall(r"attenuation ([\d.]+) ([\d.]+) ([\d.]+)", world):
                self.assertEqual((float(att[0]), float(att[1])), (0.0, 0.0), att)
                self.assertGreater(float(att[2]), 0.0)
            self.assertNotRegex(world, r"IndexedFaceSet \{[^{}]*(\{[^{}]*\}[^{}]*)*\bsolid\b")
            self.assertNotIn(" solid FALSE", world); self.assertNotIn(" solid TRUE", world)

    def test_remote_has_physics_and_body_collision_in_generated_and_shipped_world(self):
        sys.path.insert(0, os.path.join(ROOT, "tools"))
        import make_house_world
        with open(make_house_world.OUT, encoding="utf-8") as f:
            shipped = f.read()
        for world in (make_house_world.house_world(), shipped):
            remote = next(line for line in world.splitlines() if 'name "TV_remote_3"' in line)
            self.assertIn("boundingObject Pose { translation 0 0 0.4125", remote)
            self.assertIn("Box { size 0.18 0.07 0.025 }", remote)
            self.assertIn("physics Physics { density -1 mass 0.06 }", remote)

    def test_standalone_candy_box_and_stand_are_removed(self):
        sys.path.insert(0, os.path.join(ROOT, "tools"))
        import make_house_world
        labels = {item["label"] for item in house.ITEMS}
        self.assertNotIn("candy box stand", labels)
        self.assertNotIn("candy box", labels)
        self.assertEqual(len(house.CHOCOLATE_BOXES), 24)
        with open(make_house_world.OUT, encoding="utf-8") as f:
            shipped = f.read()
        for world in (make_house_world.house_world(), shipped):
            self.assertNotIn('name "candy_box_stand_', world)
            self.assertNotIn('name "candy_box_', world)

    def test_chocolate_boxes_rest_on_the_table_surface(self):
        self.assertAlmostEqual(house.CHOCOLATE_BOX_CENTER_Z,
                               house.TABLE_SURFACE_Z + house.CHOCOLATE_BOX_HEIGHT / 2)
        for box in house.CHOCOLATE_BOXES:
            item = next(item for item in house.ITEMS
                        if item["label"] == f"{box['colour']} chocolate box"
                        and math.isclose(item["x"], box["x"]) and math.isclose(item["y"], box["y"]))
            self.assertAlmostEqual(item["z"], house.TABLE_SURFACE_Z)
            self.assertAlmostEqual(box["z"], house.CHOCOLATE_BOX_CENTER_Z)

    def test_numbered_tables_have_distinct_colours_and_reachable_standing_spots(self):
        from collections import Counter
        self.assertEqual(Counter(room for _, room, _, _ in house.TABLES),
                         {"living_room": 1, "kitchen": 1, "bedroom": 1, "bathroom": 1})
        self.assertEqual(len(house.CHOCOLATE_BOXES), 6 * len(house.TABLES))
        table_items = {item["label"]: item for item in house.ITEMS if item["label"].startswith("table ")}
        self.assertEqual(set(table_items), {f"table {number}" for number in range(1, 5)})
        obstacles = [item for item in house.obstacles() if not item["label"].startswith("table ")]
        for number, room, x, y in house.TABLES:
            table_item = table_items[f"table {number}"]
            self.assertEqual(house.room_of(x, y), room)
            self.assertAlmostEqual(table_item["x"], x)
            self.assertAlmostEqual(table_item["y"], y)
            sx, sy = house.aligned_size(house.TABLE_WIDTH, house.TABLE_DEPTH, table_item["rot"])
            self.assertAlmostEqual(table_item["sx"], sx)
            self.assertAlmostEqual(table_item["sy"], sy)
            for obstacle in obstacles:              # flush against a wall means touching it, never overlapping
                overlaps = (abs(x - obstacle["x"]) < (sx + obstacle["sx"]) / 2 - 1e-6
                            and abs(y - obstacle["y"]) < (sy + obstacle["sy"]) / 2 - 1e-6)
                self.assertFalse(overlaps, (number, obstacle["label"]))
        s = session("living_room")
        for number, room, _, _ in house.TABLES:
            boxes = [box for box in house.CHOCOLATE_BOXES if box["table"] == number]
            self.assertEqual({box["colour"] for box in boxes}, set(house.CHOCOLATE_COLOURS))
            self.assertTrue(all(box["room"] == room for box in boxes))
            self.assertIsNotNone(s._object_spot(f"table {number}"), f"table {number} has no reachable standing spot")
        for first in range(1, len(house.TABLES) + 1):
            for second in range(first + 1, len(house.TABLES) + 1):
                a, b = table_items[f"table {first}"], table_items[f"table {second}"]
                if house.room_of(a["x"], a["y"]) == house.room_of(b["x"], b["y"]):
                    self.assertGreaterEqual(abs(a["x"] - b["x"]), 0.4, (first, second))
                    self.assertGreaterEqual(abs(a["y"] - b["y"]), 0.4, (first, second))
                    self.assertGreaterEqual(math.hypot(a["x"] - b["x"], a["y"] - b["y"]),
                                            1.8, (first, second))

    def test_transfer_placement_slots_leave_two_spots_free_after_initial_boxes(self):
        from orbit_ros.nao.table_manipulation import free_table_spots

        table_item = next(item for item in house.ITEMS if item["label"] == "table 1")
        bsx, bsy = house.box_world_size(table_item)
        occupied = [{"x": box["x"], "y": box["y"], "sx": bsx, "sy": bsy}
                    for box in house.CHOCOLATE_BOXES if box["table"] == 1]
        spots = free_table_spots(table_item, occupied)
        self.assertEqual(len(spots), 2)
        self.assertEqual([round(x - table_item["x"], 3) for x, _ in spots], [0.27, 0.36])

    def test_placement_puts_spots_with_a_box_under_the_right_wrist_last(self):
        # live 8 Dec (fix log #97): orange into slot 1 of table 2 (facing +x, robot's right = -y): the wrist hit green in
        # slot 2; slot 1 must rank after a spot whose right-hand side is clear
        from orbit_ros.nao.table_manipulation import placement_risk
        t2 = next(item for item in house.ITEMS if item["label"] == "table 2")
        slot = [house.table_slot_xy(t2, o) for o in house.TABLE_BOX_SLOTS]
        box = lambda k: {"x": slot[k][0], "y": slot[k][1], "sx": 0.025, "sy": 0.025}
        occupied = [box(0), box(2), box(3), box(4), box(5)]          # slot 1 and slots 6, 7 free
        r1 = placement_risk(slot[1], occupied, 0)
        r7 = placement_risk(slot[7], occupied, 0)
        r6 = placement_risk(slot[6], occupied, 0)
        self.assertEqual(r1, (True, 2))                             # green (slot 2) on the wrist side
        self.assertEqual(r7, (False, 0))
        self.assertEqual(r6, (False, 1))                            # slot 5 is on its LEFT (higher y)
        self.assertEqual(sorted([(r1, 1), (r6, 6), (r7, 7)])[0][1], 7)

    def test_a_slot_next_to_a_pushed_box_is_not_free(self):
        # live 8 Dec (fix log #94): orange pushed from slot 3 of table 2 to 5.0 cm from it; slot 3 was offered, the purple
        # box placed there, and picking purple up again pushed orange 2 cm
        from orbit_ros.nao.table_manipulation import free_table_spots
        t2 = next(item for item in house.ITEMS if item["label"] == "table 2")
        bsx, bsy = house.box_world_size(t2)
        slot3 = house.table_slot_xy(t2, house.TABLE_BOX_SLOTS[3])
        pushed = {"x": 9.8309, "y": 6.2109, "sx": bsx, "sy": bsy}
        self.assertAlmostEqual(math.dist(slot3, (pushed["x"], pushed["y"])), 0.050, places=3)
        spots = free_table_spots(t2, [pushed])
        self.assertNotIn(tuple(round(v, 4) for v in slot3), {tuple(round(v, 4) for v in s) for s in spots})
        self.assertEqual(len(free_table_spots(t2, [])), 8)

    def test_all_table_boxes_and_placement_slots_have_safe_approaches(self):
        from orbit_ros.nao.reach_kinematics import ARM_JOINTS
        from orbit_ros.nao.table_manipulation import GRASP_HEIGHT_OFFSET, find_approach, free_table_spots

        limits = [(-2.08567, 2.08567), (-1.32645, 0.314159),
                  (-2.08567, 2.08567), (0, 1.54462), (-1.82387, 1.82387)]
        positions = {
            name: {"position_rad": value, "min_rad": low, "max_rad": high}
            for name, value, (low, high) in zip(ARM_JOINTS, (1.4, 0.0, 0.0, 0.5, 0.0), limits)
        }
        obstacles = house.obstacles()
        tables = {item["label"]: item for item in house.ITEMS if item["label"].startswith("table ")}

        def approach(target, table, start):
            return find_approach(target, table, obstacles, start, positions, limits, HumanoidSession.CLEAR_TIGHT,
                                 robot_z=0.3057)

        source_approaches = {}
        for box in house.CHOCOLATE_BOXES:
            result = approach((box["x"], box["y"], box["z"]), tables[f"table {box['table']}"],
                              house.ROOMS[box["room"]][0][:2])
            self.assertIsNotNone(result, (box["table"], box["colour"]))
            self.assertAlmostEqual(result.target[2], box["z"] + GRASP_HEIGHT_OFFSET)
            source_approaches[(box["table"], box["colour"])] = result

        for number, room, x, y in house.TABLES:
            for offset in house.TABLE_BOX_SLOTS:
                result = approach((*house.table_slot_xy(tables[f"table {number}"], offset), house.CHOCOLATE_BOX_CENTER_Z),
                                  tables[f"table {number}"], house.ROOMS[room][0][:2])
                self.assertIsNotNone(result, (number, offset))

        for first in range(1, len(house.TABLES) + 1):
            start = source_approaches[(first, "red")].preposition
            for second in range(first + 1, len(house.TABLES) + 1):
                goal = source_approaches[(second, "red")].preposition
                self.assertIsNotNone(house.plan_path(start, goal, obstacles, HumanoidSession.CLEAR_TIGHT),
                                     (first, second))

        destination = tables["table 1"]
        bsx, bsy = house.box_world_size(destination)
        occupied = [{"x": box["x"], "y": box["y"], "sx": bsx, "sy": bsy}
                    for box in house.CHOCOLATE_BOXES if box["table"] == 1]
        last_table = max(number for number, _, _, _ in house.TABLES)
        for spot in free_table_spots(destination, occupied):
            result = approach((*spot, house.CHOCOLATE_BOX_CENTER_Z), destination,
                              source_approaches[(last_table, "red")].base)
            self.assertIsNotNone(result, (f"table {last_table} red", "table 1", spot))

class TestJointTrajectories(unittest.TestCase):
    class Motor:
        def __init__(self):
            self.value = 0.0
            self.commands = []
        def getName(self): return "test"
        def getPositionSensor(self): return self
        def enable(self, dt): pass
        def getValue(self): return self.value
        def getMinPosition(self): return -1
        def getMaxPosition(self): return 1
        def getMaxVelocity(self): return 2
        def setPosition(self, value):
            self.commands.append(value)
            self.value = value

    def nao(self):
        nao = object.__new__(WebotsNao)
        nao.dt = 100
        nao.node = mock.Mock()
        nao.node.getOrientation.return_value = [1, 0, 0, 0, 1, 0, 0, 0, 1]
        nao.step = mock.Mock()
        return nao

    def _box_nodes(self, tipped_name):
        def node_for(item, tipped):
            n = mock.Mock()
            size = mock.Mock(); size.getTypeName.return_value = "Box"
            size.getField.return_value.getSFVec3f.return_value = [*house.CHOCOLATE_BOX_SIZE, item["sz"]]
            pose = mock.Mock(); pose.getTypeName.return_value = "Pose"
            fields = {"translation": mock.Mock(getSFVec3f=mock.Mock(return_value=[0, 0, house.CHOCOLATE_BOX_HEIGHT / 2])),
                      "children": mock.Mock(getCount=mock.Mock(return_value=1), getMFNode=mock.Mock(return_value=size))}
            pose.getField.side_effect = fields.get
            phys = mock.Mock(); phys.getField.return_value.getSFFloat.return_value = item["mass"]
            top = {"boundingObject": mock.Mock(getSFNode=mock.Mock(return_value=pose)),
                   "physics": mock.Mock(getSFNode=mock.Mock(return_value=phys))}
            n.getField.side_effect = top.get
            n.getPosition.return_value = [item["x"], item["y"], item["z"]]
            n.getOrientation.return_value = [1, 0, 0, 0, 0, -1, 0, 1, 0] if tipped else [1, 0, 0, 0, 1, 0, 0, 0, 1]
            return n
        out = {}
        for i, it in enumerate(house.ITEMS):
            if it["label"].endswith(" chocolate box"):
                name = f"{it['label'].replace(' ', '_')}_{i}"
                out[name] = node_for(it, name == tipped_name)
        return out

    def test_one_tipped_box_does_not_block_records_when_allowed(self):
        # live 8 Dec (fix log #96): a red box knocked off table 2 made every later transfer fail
        nodes = self._box_nodes("red_chocolate_box_48")
        nao = self.nao()
        with self.assertRaises(ValueError):
            nao.chocolate_box_records(nodes)                   # default unchanged: callers that need all upright
        recs = nao.chocolate_box_records(nodes, allow_tipped=True)
        self.assertEqual(len(recs), 24)
        self.assertEqual([r["name"] for r in recs if r["tipped"]], ["red_chocolate_box_48"])

    def test_minimum_jerk_starts_slowly_and_reaches_target(self):
        motor = self.Motor()
        result = self.nao()._trajectory([motor], [(1.0, [0.3])], lambda: False, max_delta=0.35)
        self.assertEqual(result["status"], "ok")
        self.assertAlmostEqual(motor.commands[-1], 0.3)
        self.assertLess(motor.commands[0], 0.03)
        self.assertGreater(motor.commands[5] - motor.commands[4], motor.commands[1] - motor.commands[0])

    def test_invalid_target_or_velocity_never_commands_motor(self):
        for duration, target in ((1.0, 0.4), (0.01, 0.3), (1.0, 2.0)):
            motor = self.Motor()
            with self.assertRaises(ValueError):
                self.nao()._trajectory([motor], [(duration, [target])], lambda: False, max_delta=0.35)
            self.assertEqual(motor.commands, [])

    def test_cancel_holds_current_position(self):
        motor = self.Motor()
        checks = iter([False, False, True, True])
        result = self.nao()._trajectory([motor], [(1.0, [0.3])], lambda: next(checks))
        self.assertEqual(result["status"], "cancelled")
        self.assertLess(motor.value, 0.3)
        self.assertEqual(motor.commands[-1], motor.commands[-2])

    def test_smooth_playback_interpolates_motion_keyframes(self):
        nao = self.nao()
        motor = self.Motor()
        nao._motions = {"wave": ([motor], [(0, [0.0]), (200, [0.2]), (400, [0.0])])}
        result = nao.play_smooth("wave", lambda: False)
        self.assertEqual(result["status"], "ok")
        self.assertTrue(any(0 < angle < 0.2 for angle in motor.commands))
        self.assertAlmostEqual(motor.value, 0.0)

    def test_smooth_wave_merges_linear_samples_but_keeps_turns_and_holds(self):
        nao = self.nao()
        motor = self.Motor()
        nao._motions = {"wave": ([motor], [(0, [0.0]), (40, [0.1]), (80, [0.2]),
                                           (120, [0.3]), (160, [0.3]), (200, [0.2]),
                                           (240, [0.1])])}
        nao._trajectory = mock.Mock(return_value={"status": "ok"})
        nao.play_smooth("wave", lambda: False)
        frames = nao._trajectory.call_args.args[1]
        self.assertEqual([values for _, values in frames], [[0.0], [0.3], [0.3], [0.1]])
        for (duration, _), expected in zip(frames, (3.0, 0.36, 0.12, 0.24)):
            self.assertAlmostEqual(duration, expected)

    def test_smooth_walking_keeps_original_keyframes(self):
        nao = self.nao()
        motor = self.Motor()
        nao._motions = {"forward": ([motor], [(0, [0.0]), (40, [0.1]), (80, [0.2])])}
        nao._trajectory = mock.Mock(return_value={"status": "ok"})
        nao.play_smooth("forward", lambda: False)
        self.assertEqual(len(nao._trajectory.call_args.args[1]), 3)

    def test_fall_stops_trajectory(self):
        nao = self.nao()
        nao.node.getOrientation.return_value = [1, 0, 0, 0, 1, 0, 0, 0, 0]
        motor = self.Motor()
        result = nao._trajectory([motor], [(1.0, [0.3])], lambda: False)
        self.assertEqual(result["status"], "failed")
        self.assertEqual(motor.value, 0.0)

    def test_blocked_joint_holds_measured_position_after_failure(self):
        class BlockedMotor(self.Motor):
            def setPosition(self, target):
                self.commands.append(target)
                self.value = min(target, 0.05)

        motor = BlockedMotor()
        result = self.nao()._trajectory([motor], [(1.0, [0.3])], lambda: False)
        self.assertEqual(result["status"], "failed")
        self.assertAlmostEqual(motor.commands[-1], 0.05)

    def test_monitored_trajectory_stops_and_holds_on_contact(self):
        motor = self.Motor()
        checks = iter((None, None, "robot contacted the protected TV remote; approach stopped"))
        result = self.nao()._trajectory([motor], [(1.0, [0.3])], lambda: False,
                                        monitor=lambda: next(checks))
        self.assertEqual(result["status"], "failed")
        self.assertIn("protected TV remote", result["message"])
        self.assertLess(motor.value, 0.3)
        self.assertEqual(motor.commands[-1], motor.commands[-2])

    def test_monitor_checks_after_final_settling_step(self):
        nao = self.nao()
        motor = self.Motor()
        checks = iter([None] * 15 + ["contact after settling"])
        result = nao._trajectory([motor], [(1.0, [0.3])], lambda: False,
                                 monitor=lambda: next(checks))
        self.assertEqual(result["status"], "failed")
        self.assertEqual(result["message"], "contact after settling")
        self.assertEqual(motor.commands[-1], motor.value)

    def test_protected_object_stops_on_matching_contact_or_displacement(self):
        nao = self.nao()
        nao.sup = mock.Mock()
        children = nao.sup.getRoot.return_value.getField.return_value
        remote = mock.Mock()
        children.getCount.return_value = 1
        children.getMFNode.return_value = remote
        name, physics, bounding = mock.Mock(), mock.Mock(), mock.Mock()
        name.getSFString.return_value = "TV_remote_3"
        remote.getField.side_effect = lambda field: {"name": name, "physics": physics, "boundingObject": bounding}[field]
        remote.getPosition.return_value = [1.0, 2.0, 3.0]
        remote.getContactPoints.return_value = [mock.Mock(point=[1, 2, 3])]
        nao.node.getContactPoints.return_value = []
        monitor = nao.protect_object("TV remote")
        self.assertIsNone(monitor())
        nao.node.getContactPoints.return_value = [mock.Mock(point=[1, 2, 3])]
        self.assertIn("contacted", monitor())
        nao.node.getContactPoints.return_value = []
        remote.getPosition.return_value = [1.006, 2, 3]
        self.assertIn("moved", monitor())
        physics.getSFNode.return_value = None
        with self.assertRaisesRegex(ValueError, "physics"):
            nao.protect_object("TV remote")
        physics.getSFNode.return_value = mock.Mock()
        children.getCount.return_value = 0
        with self.assertRaisesRegex(ValueError, "exactly one"):
            nao.protect_object("TV remote")
        children.getCount.return_value = 2
        with self.assertRaisesRegex(ValueError, "exactly one"):
            nao.protect_object("TV remote")

    def test_joint_validation_and_schema(self):
        server = HumanoidMcpServer(session())
        tool = next(t for t in server.tool_defs() if t["name"] == "move_joints")
        self.assertEqual(set(tool["inputSchema"]["properties"]["targets"]["properties"]), set(JOINT_NAMES))
        self.assertFalse(validate_humanoid_call("move_joints", {"targets": {"LPhalanx1": 0.1}, "duration_s": 2, "experimental": True}, False, False))
        for args in ({"targets": {"bad": 0.1}, "duration_s": 2, "experimental": True},
                     {"targets": {"LHipPitch": float("nan")}, "duration_s": 2, "experimental": True},
                     {"targets": {"LHipPitch": 0.1}, "duration_s": 2, "experimental": 1}):
            self.assertTrue(validate_humanoid_call("move_joints", args, False, False))

    def test_positions_fail_if_any_device_is_missing(self):
        nao = self.nao()
        nao.sup = mock.Mock()
        nao.sup.getDevice.return_value = None
        with self.assertRaisesRegex(ValueError, "unavailable"):
            nao.joint_positions()

    def test_fake_backend_does_not_claim_to_move_joints(self):
        result = session().robot_call("move_joints", {
            "targets": {"LShoulderPitch": 0.1}, "duration_s": 2, "experimental": True})
        self.assertEqual(result["status"], "rejected")

    def test_reach_requires_explicit_consent_webots_and_clearance(self):
        args = {"x": 1.0, "y": 2.0, "z": 0.3, "experimental": True}
        self.assertTrue(validate_humanoid_call("reach_point", {**args, "experimental": 1}, False, False))
        self.assertTrue(validate_humanoid_call("reach_point", {**args, "z": float("nan")}, False, False))
        self.assertEqual(session().robot_call("reach_point", args)["status"], "rejected")
        s = session()
        s.sim = "webots"
        s.nao.reach_point = mock.Mock()
        s._boxes = mock.Mock(return_value=[{"x": s.nao.x, "y": s.nao.y, "sx": 0.1, "sy": 0.1}])
        self.assertEqual(s._t_reach_point(**args)["status"], "vetoed")
        s.nao.reach_point.assert_not_called()
        tool = next(t for t in HumanoidMcpServer(session()).tool_defs() if t["name"] == "reach_point")
        self.assertEqual(tool["inputSchema"]["properties"]["z"]["type"], "number")

    def test_reach_checks_wrist_feedback_before_and_after_motion(self):
        from orbit_ros.nao.reach_kinematics import ARM_JOINTS, grasp_center

        nao = self.nao()
        nao.node.getPosition.return_value = [0, 0, 0]
        nao.node.getOrientation.return_value = [1, 0, 0, 0, 1, 0, 0, 0, 1]
        angles = dict(zip(ARM_JOINTS, [1.4, 0, 0, 0, 0]))
        limits = [(-2.08567, 2.08567), (-1.32645, 0.314159),
                  (-2.08567, 2.08567), (0, 1.54462), (-1.82387, 1.82387)]
        def positions():
            return {name: {"position_rad": angles[name], "min_rad": lo, "max_rad": hi}
                    for name, (lo, hi) in zip(ARM_JOINTS, limits)}
        nao.joint_positions = mock.Mock(side_effect=positions)
        nao._right_grasp_center = mock.Mock(side_effect=lambda: grasp_center(list(angles.values())).tolist())
        def move(targets, duration, stopped):
            angles.update(targets)
            return {"status": "ok"}
        nao.move_joints = mock.Mock(side_effect=move)
        target = grasp_center([0.8, 0, 0, 0, 0]).tolist()
        result = nao.reach_point(target, lambda: False)
        self.assertEqual(result["status"], "ok")
        self.assertLessEqual(result["data"]["error_m"], 0.02)
        self.assertGreater(nao.move_joints.call_count, 0)
        nao.move_joints.reset_mock()
        nao._right_grasp_center = mock.Mock(return_value=[5, 5, 5])
        self.assertEqual(nao.reach_point(target, lambda: False)["status"], "rejected")
        nao.move_joints.assert_not_called()

    def test_reach_rejects_unreachable_point_without_motion(self):
        from orbit_ros.nao.reach_kinematics import solve_grasp_center
        limits = [(-2.08567, 2.08567), (-1.32645, 0.314159),
                  (-2.08567, 2.08567), (0, 1.54462), (-1.82387, 1.82387)]
        self.assertIsNone(solve_grasp_center([2, 0, 0], [1.4, 0, 0, 0, 0], limits))

    def test_reach_uses_planned_arm_seed_when_current_configuration_stalls(self):
        from orbit_ros.nao.reach_kinematics import ARM_JOINTS, grasp_center, solve_grasp_center

        nao = self.nao()
        nao.node.getPosition.return_value = [0.0, 0.0, 0.0]
        angles = dict(zip(ARM_JOINTS, (1.4, 0.0, 0.0, 0.5, 0.0)))
        limits = [(-2.08567, 2.08567), (-1.32645, 0.314159),
                  (-2.08567, 2.08567), (0, 1.54462), (-1.82387, 1.82387)]
        target = [-0.040750073, -0.311559676, 0.041]
        arm_seed = [2.08567, -1.26685045, -0.41999680, 0.36029278, 0.68066276]

        def positions():
            return {name: {"position_rad": angles[name], "min_rad": low, "max_rad": high}
                    for name, (low, high) in zip(ARM_JOINTS, limits)}

        self.assertIsNone(solve_grasp_center(target, [angles[name] for name in ARM_JOINTS], limits))
        self.assertIsNotNone(solve_grasp_center(target, arm_seed, limits))
        nao.joint_positions = mock.Mock(side_effect=positions)
        nao._right_grasp_center = mock.Mock(
            side_effect=lambda: grasp_center([angles[name] for name in ARM_JOINTS]).tolist())
        nao.move_joints = mock.Mock(side_effect=lambda targets, duration, stopped:
                                    (angles.update(targets) or {"status": "ok"}))

        result = nao.reach_point(target, lambda: False, arm_seed=arm_seed)

        self.assertEqual(result["status"], "ok", result["message"])
        self.assertGreater(nao.move_joints.call_count, 0)

    def test_reach_model_matches_recorded_standing_wrist(self):
        from orbit_ros.nao.reach_kinematics import grasp_center
        local = grasp_center([0.8, 0, 0, 0, 0])
        world = [4.8 - local[0], 3.1 - local[1], 0.334 + local[2]]
        recorded = [4.6523146201, 3.2129736938, 0.2592325932]
        self.assertLess(math.dist(world, recorded), 0.005)

    def test_grasp_requires_webots_and_explicit_consent(self):
        self.assertTrue(validate_humanoid_call("test_grasp", {"experimental": 1}, False, False))
        self.assertEqual(session().robot_call("test_grasp", {"experimental": True})["status"], "rejected")
        tool = next(t for t in HumanoidMcpServer(session()).tool_defs() if t["name"] == "test_grasp")
        self.assertIn("experimental", tool["inputSchema"]["required"])

    def test_grasp_does_not_bypass_clearance(self):
        s = session()
        s.sim = "webots"
        s.nao.test_grasp = mock.Mock()
        s._boxes = mock.Mock(return_value=[{"x": s.nao.x, "y": s.nao.y, "sx": 0.1, "sy": 0.1}])
        self.assertEqual(s._t_test_grasp(True)["status"], "vetoed")
        s.nao.test_grasp.assert_not_called()

    def test_removed_candy_pickup_tool_is_not_offered(self):
        self.assertNotIn("pick_up_candy_box", HUMANOID_TOOLS)
        self.assertNotIn("pick_up_candy_box", [t["name"] for t in HumanoidMcpServer(session()).tool_defs()])

    def test_awake_physics_restores_sleep_setting_even_on_failure(self):
        nao = self.nao()
        nao.sup = mock.Mock()
        children = nao.sup.getRoot.return_value.getField.return_value
        children.getCount.return_value = 1
        world = children.getMFNode.return_value
        world.getTypeName.return_value = "WorldInfo"
        sleep = world.getField.return_value
        sleep.getSFFloat.return_value = 1.0
        with self.assertRaisesRegex(RuntimeError, "test failure"):
            nao._with_awake_physics(mock.Mock(side_effect=RuntimeError("test failure")))
        self.assertEqual(sleep.setSFFloat.call_args_list, [mock.call(10.0), mock.call(1.0)])

    def test_grasp_contact_matches_prop_and_finger(self):
        nao = self.nao()
        nao.sup = mock.Mock()
        prop = mock.Mock()
        prop.getContactPoints.return_value = [mock.Mock(point=[1, 2, 3])]
        nao.node.getContactPoints.return_value = [
            mock.Mock(point=[1, 2, 3], node_id=1),
            mock.Mock(point=[1, 2, 3.1], node_id=2),
            mock.Mock(point=[1, 2, 3], node_id=3)]
        self.assertEqual(nao._grasp_contacts(prop, {1: "RPhalanx1", 2: "RPhalanx2"}), ["RPhalanx1"])

    def test_grasp_rejects_duplicate_contact_nodes(self):
        nao = self.nao()
        nao.sup = mock.Mock()
        endpoint = nao.sup.getFromDevice.return_value.getParentNode.return_value.getField.return_value.getSFNode.return_value
        endpoint.getId.return_value = 42
        with self.assertRaisesRegex(ValueError, "not distinct"):
            nao._finger_node_ids(["RPhalanx1", "RPhalanx7"])

    def test_grasp_requires_contact_and_lift_and_removes_test_prop(self):
        for contact, lift, expected in (([], 0.03, "failed"), (["RPhalanx1"], 0.03, "failed"),
                                        (["RPhalanx1", "RPhalanx7"], 0.0, "failed"),
                                        (["RPhalanx1", "RPhalanx7"], 0.03, "ok")):
            with self.subTest(contact=contact, lift=lift):
                nao = self.nao()
                nao.sup = mock.Mock()
                nao.node.getPosition.return_value = [4.8, 3.1, 0.334]
                prop = mock.Mock()
                stand = mock.Mock()
                prop.getPosition.side_effect = lambda: [4.617, 3.1, 0.185 + (lift if positions["RShoulderPitch"] < 0.6 else 0)]
                nao.sup.getFromDef.side_effect = [None, None, stand, prop]
                wrist = nao.sup.getFromDevice.return_value.getParentNode.return_value.getField.return_value.getSFNode.return_value
                wrist.getPosition.return_value = [4.55, 3.1, 0.2]
                wrist.getOrientation.return_value = [1, 0, 0, 0, 1, 0, 0, 0, 1]
                positions = {name: 0.0 for name in JOINT_NAMES}
                positions["RShoulderPitch"] = 1.4
                nao.joint_positions = mock.Mock(side_effect=lambda: {
                    name: {"position_rad": value} for name, value in positions.items()})
                def move(targets, duration, stopped, allow_contact_stop=False):
                    positions.update(targets)
                    return {"status": "ok"}
                nao.move_joints = mock.Mock(side_effect=move)
                nao._finger_node_ids = mock.Mock(return_value={1: "RPhalanx1", 2: "RPhalanx7"})
                nao._grasp_contacts = mock.Mock(return_value=contact)
                nao._grasp_contact_debug = mock.Mock(return_value={})
                result = nao.test_grasp(lambda: False)
                self.assertEqual(result["status"], expected)
                prop.remove.assert_called_once()
                stand.remove.assert_called_once()
                if expected == "ok":
                    closing_calls = [call for call in nao.move_joints.call_args_list
                                     if call.kwargs.get("allow_contact_stop")]
                    # one closure step (contacts found at once) + the squeeze past the contact (fix log #77)
                    self.assertEqual(len(closing_calls), 2)
                    closure, squeeze = closing_calls[0].args[0], closing_calls[1].args[0]
                    for name, value in squeeze.items():
                        self.assertAlmostEqual(value, max(0.0, closure[name] - nao.GRASP_TEST_SQUEEZE_RAD))

    def _grasp_nao(self, contacts_by_call):
        nao = self.nao()
        nao.sup = mock.Mock()
        nao.node.getPosition.return_value = [4.8, 3.1, 0.334]
        prop, stand = mock.Mock(), mock.Mock()
        positions = {name: 0.0 for name in JOINT_NAMES}
        positions["RShoulderPitch"] = 1.4
        prop.getPosition.side_effect = lambda: [4.617, 3.1, 0.185 + (0.03 if positions["RShoulderPitch"] < 0.6 else 0)]
        nao.sup.getFromDef.side_effect = [None, None, stand, prop]
        wrist = nao.sup.getFromDevice.return_value.getParentNode.return_value.getField.return_value.getSFNode.return_value
        wrist.getPosition.return_value = [4.55, 3.1, 0.2]
        wrist.getOrientation.return_value = [1, 0, 0, 0, 1, 0, 0, 0, 1]
        nao.joint_positions = mock.Mock(side_effect=lambda: {n: {"position_rad": v} for n, v in positions.items()})
        def move(targets, duration, stopped, allow_contact_stop=False):
            positions.update(targets)
            return {"status": "ok"}
        nao.move_joints = mock.Mock(side_effect=move)
        nao._finger_node_ids = mock.Mock(return_value={1: "RPhalanx1", 2: "RPhalanx7"})
        nao._grasp_contacts = mock.Mock(side_effect=contacts_by_call)
        nao._grasp_contact_debug = mock.Mock(return_value={})
        return nao, prop, stand

    def test_grasp_without_squeeze_keeps_the_old_single_closure(self):
        nao, prop, stand = self._grasp_nao(lambda *a: ["RPhalanx1", "RPhalanx7"])
        with mock.patch.object(type(nao), "GRASP_TEST_SQUEEZE_RAD", 0.0):
            result = nao.test_grasp(lambda: False)
        self.assertEqual(result["status"], "ok")
        self.assertEqual(len([c for c in nao.move_joints.call_args_list if c.kwargs.get("allow_contact_stop")]), 1)
        prop.remove.assert_called_once(); stand.remove.assert_called_once()

    def test_grasp_fails_when_the_squeeze_loses_the_prop(self):
        replies = iter([["RPhalanx1", "RPhalanx7"], ["RPhalanx1"]])        # contact at closure, one finger left after
        nao, prop, stand = self._grasp_nao(lambda *a: next(replies))
        result = nao.test_grasp(lambda: False)
        self.assertEqual(result["status"], "failed")
        self.assertIn("squeezing", result["message"])
        prop.remove.assert_called_once(); stand.remove.assert_called_once()

    def _stray_nao(self, box_center, contacts):
        nao = self.nao()
        nao.sup = mock.Mock()
        box = mock.Mock()
        nao._named_root_nodes = mock.Mock(return_value={"red_chocolate_box_" + str(i): box for i in range(200)})
        centre = {"c": list(box_center)}
        nao._box_center = mock.Mock(side_effect=lambda node: list(centre["c"]))
        nao._right_grasp_center = mock.Mock(return_value=[3.0, 4.0, 0.38])
        nao._finger_node_ids = mock.Mock(return_value={1: "RPhalanx1"})
        nao._grasp_contacts = mock.Mock(return_value=contacts)
        nao.release_held_box = mock.Mock()
        fingers = {f"RPhalanx{i}": 0.02 for i in range(1, 9)}   # clamped shut, as live
        nao.joint_positions = mock.Mock(side_effect=lambda: {n: {"position_rad": v} for n, v in fingers.items()})
        def moved(targets, *a, **k):
            for n, v in targets.items():                     # the real trajectory limit (live 8 Dec: it raised here)
                if abs(v - fingers[n]) > 0.35: raise ValueError(f"{n} change exceeds 0.35 radians")
            fingers.update(targets)
            if all(v >= 0.99 for v in fingers.values()):
                centre["c"] = [3.1, 4.1, 0.05]              # the box drops once the fingers are open
            return {"status": "ok"}
        nao.move_joints = mock.Mock(side_effect=moved)
        nao.step = mock.Mock()
        nao._fingers = fingers
        return nao

    def test_scene_start_releases_a_box_left_in_the_hand_over_a_table(self):
        from orbit_ros.nao import house
        b = house.CHOCOLATE_BOXES[0]                         # the hand holds a box just above its own table
        nao = self._stray_nao([b["x"], b["y"], 0.40], ["RPhalanx1"])
        nao._right_grasp_center = mock.Mock(return_value=[b["x"] + 0.01, b["y"], 0.41])
        out = nao.release_stray_box()
        self.assertTrue(out and out[0]["box"] == "red chocolate box" and out[0]["still_in_hand"] is False)
        self.assertEqual(out[0]["after"], [3.1, 4.1, 0.05])
        nao.release_held_box.assert_called_once_with(force=True)
        targets = nao.move_joints.call_args[0][0]
        self.assertEqual(set(targets), {f"RPhalanx{i}" for i in range(1, 9)})
        self.assertTrue(all(abs(v - 1.0) < 1e-9 for v in targets.values()))      # fully open at the end
        self.assertGreater(nao.move_joints.call_count, 1)                         # in steps under the 0.35 rad limit

    def test_a_box_near_the_hand_without_finger_contact_is_left_alone(self):
        from orbit_ros.nao import house
        b = house.CHOCOLATE_BOXES[0]                         # a box standing on its table beside the hanging hand
        nao = self._stray_nao([b["x"], b["y"], house.CHOCOLATE_BOX_CENTER_Z], [])
        nao._right_grasp_center = mock.Mock(return_value=[b["x"] + 0.03, b["y"], 0.40])
        self.assertIsNone(nao.release_stray_box())
        nao.move_joints.assert_not_called(); nao.release_held_box.assert_not_called()

    def test_a_box_wedged_in_the_hand_over_the_station_deck_is_kept_not_dropped(self):
        # live 8 Dec: the box hung at z 0.18 m against the palm, touching no finger, above the station deck. It is held
        # (nothing in the house is that high there) but letting it go would drop it on the deck: since #102 it is kept
        nao = self._stray_nao([5.34, 3.554, 0.18], [])
        nao._right_grasp_center = mock.Mock(return_value=[5.37, 3.52, 0.19])
        out = nao.release_stray_box()
        self.assertTrue(out and out[0]["kept_in_hand"] and out[0]["still_in_hand"])
        self.assertEqual(out[0]["would_land_on"], "home station deck")
        nao.release_held_box.assert_not_called(); nao.move_joints.assert_not_called()

    def test_a_box_held_over_the_bedroom_floor_is_kept_in_the_hand(self):
        # fix log #102, live 8 Dec: box_routes4 left the blue box of table 3 in the hand at (8.38, 3.57, 0.459); the next
        # scene start let it go and it fell to the bedroom floor, out of the hand's reach
        nao = self._stray_nao([8.3806, 3.5727, 0.4593], ["RPhalanx2", "RPhalanx7"])
        nao._right_grasp_center = mock.Mock(return_value=[8.39, 3.56, 0.46])
        out = nao.release_stray_box()
        self.assertTrue(out and out[0]["kept_in_hand"])
        self.assertEqual(out[0]["would_land_on"], "floor")
        self.assertTrue(out[0]["name"].startswith("red_chocolate_box_"))
        nao.release_held_box.assert_not_called(); nao.move_joints.assert_not_called()

    def test_landing_surface_is_the_highest_top_under_the_box(self):
        from orbit_ros.nao import house
        b = house.CHOCOLATE_BOXES[0]
        self.assertEqual(house.landing_surface(b["x"], b["y"], 0.45), f"table {b['table']}")
        self.assertEqual(house.landing_surface(8.38, 3.57, 0.459), "floor")
        self.assertEqual(house.landing_surface(3.0, 4.0, 0.6), "TV stand")
        self.assertEqual(house.landing_surface(3.0, 4.0, 0.379), "floor")     # below the TV stand's top: under it

    def test_forced_release_unlocks_a_connector_this_process_thinks_is_open(self):
        # a lock made by an earlier process reads isLocked() False in this one (initialised from the world file)
        nao = self.nao()
        conn = mock.Mock(); conn.isLocked.return_value = False
        nao.hand_connector = mock.Mock(return_value=conn); nao.step = mock.Mock()
        nao.release_held_box()
        conn.unlock.assert_not_called()
        nao.release_held_box(force=True)
        conn.unlock.assert_called_once()

    def test_box_support_finds_tables_and_floor_and_nothing_in_mid_air(self):
        from orbit_ros.nao import house
        b = house.CHOCOLATE_BOXES[0]
        self.assertEqual(house.box_support(b["x"], b["y"], house.CHOCOLATE_BOX_CENTER_Z), f"table {b['table']}")
        self.assertEqual(house.box_support(2.6, 2.9, 0.0125), "floor")
        self.assertEqual(house.box_support(2.6, 2.9, 0.02), "floor")        # tipped on its side
        self.assertIsNone(house.box_support(5.34, 3.554, 0.18))              # live 8 Dec: wedged in the hand

    def test_no_box_near_the_hand_does_nothing(self):
        nao = self._stray_nao([5.0, 5.0, 0.375], ["RPhalanx1"])
        self.assertIsNone(nao.release_stray_box())
        nao.move_joints.assert_not_called()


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


class TestBenchmarkCompare(unittest.TestCase):
    def test_explicit_summary_files_and_directory_are_compared(self):
        with tempfile.TemporaryDirectory() as directory:
            paths = []
            for index, rate in enumerate((0.5, 1.0)):
                run = os.path.join(directory, str(index))
                os.mkdir(run)
                path = os.path.join(run, "summary.json")
                with open(path, "w", encoding="utf-8") as stream:
                    json.dump({"success_rate": rate, "goal_conditioned_success": rate,
                               "spl": rate, "true_collisions": index}, stream)
                paths.append(path)
            s = HumanoidSession(sim="fake", log_dir=False, memory=False)
            srv = HumanoidMcpServer(s, "test")
            for inputs in (paths, [directory]):
                result, is_error = srv.call_tool("benchmark_compare", {"paths": inputs})
                self.assertFalse(is_error)
                self.assertEqual(result["aggregate"]["runs"], 2)
                self.assertEqual(result["aggregate"]["success_rate"], 0.75)
                self.assertEqual(result["aggregate"]["true_collisions"], 1)


class TestCameraDetection(unittest.TestCase):
    def test_colour_segmentation_finds_all_chocolate_colours_in_camera_pixels(self):
        import io
        from PIL import Image, ImageDraw
        from orbit_ros.nao.camera_detection import CameraDetector
        image = Image.new("RGB", (160, 120), (90, 90, 90))
        draw = ImageDraw.Draw(image)
        for index, rgb in enumerate(house.CHOCOLATE_COLOURS.values()):
            x = 8 + index * 24
            draw.rectangle((x, 45, x + 14, 55), fill=tuple(round(channel * 255) for channel in rgb))
        buffer = io.BytesIO()
        image.save(buffer, format="PNG")
        result = CameraDetector().detect_box_colours(buffer.getvalue(), tuple(house.CHOCOLATE_COLOURS))
        self.assertEqual({detection["colour"] for detection in result["detections"]}, set(house.CHOCOLATE_COLOURS))
        self.assertEqual(result["perception"], "image")

    def test_colour_segmentation_rejects_floor_sized_colour_patches(self):
        import io
        from PIL import Image, ImageDraw
        from orbit_ros.nao.camera_detection import CameraDetector
        image = Image.new("RGB", (160, 120), (90, 90, 90))
        draw = ImageDraw.Draw(image)
        orange = tuple(round(channel * 255) for channel in house.CHOCOLATE_COLOURS["orange"])
        draw.polygon(((0, 65), (35, 65), (35, 95), (18, 88), (0, 95)), fill=orange)
        draw.rectangle((70, 45, 80, 55), fill=orange)
        draw.rectangle((130, 10, 132, 12), fill=orange)
        buffer = io.BytesIO()
        image.save(buffer, format="PNG")
        result = CameraDetector().detect_box_colours(buffer.getvalue(), ("orange",))
        self.assertEqual(len(result["detections"]), 1)
        self.assertEqual(result["detections"][0]["bbox_xyxy"], [70, 45, 81, 56])

    def test_colour_segmentation_tolerates_camera_gaps_in_box_pixels(self):
        import io
        from PIL import Image
        from orbit_ros.nao.camera_detection import CameraDetector
        image = Image.new("RGB", (160, 120), (90, 90, 90))
        red = tuple(round(channel * 255) for channel in house.CHOCOLATE_COLOURS["red"])
        for y in range(45, 60):
            for x in range(50, 70):
                if (x + y) % 3:
                    image.putpixel((x, y), red)
        buffer = io.BytesIO()
        image.save(buffer, format="PNG")

        result = CameraDetector().detect_box_colours(buffer.getvalue(), ("red",))

        self.assertEqual(len(result["detections"]), 1)
        self.assertEqual(result["detections"][0]["bbox_xyxy"], [50, 45, 70, 60])

    def test_detect_objects_uses_camera_image_without_moving(self):
        s = session(sim="fake")
        before = s.nao.pose()
        data = {"source": "nao_top_camera", "perception": "image", "model": "yolov8n",
                "image_width": 160, "image_height": 120,
                "detections": [{"label": "chair", "confidence": 0.9, "bbox_xyxy": [1, 2, 30, 40]}]}
        with mock.patch.object(s.nao, "camera_png", return_value=b"camera frame"), \
             mock.patch("orbit_ros.nao.camera_detection.CameraDetector.detect", return_value=data) as detect:
            result, is_error = HumanoidMcpServer(s, "test").call_tool("detect_objects", {})
        self.assertFalse(is_error)
        self.assertEqual(result["data"], data)
        detect.assert_called_once_with(b"camera frame")
        self.assertEqual(s.nao.pose(), before)

    def test_detect_objects_reports_missing_camera_and_detector_failure(self):
        s = session(sim="fake")
        self.assertEqual(s.robot_call("detect_objects", {})["status"], "failed")
        with mock.patch.object(s.nao, "camera_png", return_value=b"frame"), \
             mock.patch("orbit_ros.nao.camera_detection.CameraDetector.detect", side_effect=RuntimeError("model missing")):
            result = s.robot_call("detect_objects", {})
        self.assertEqual(result["status"], "error")
        self.assertIn("model missing", result["message"])
        self.assertFalse(s.restart_required)

    def test_detect_objects_adds_scene_from_the_measured_camera_pose(self):
        # Webots: the picture comes with the camera's measured pose; each detection gets a 3D position only from the map
        # or a ray cast, a room and a track id, and is marked observed, not reached. The robot does not move.
        from orbit_ros.nao import scene_labels
        from tests.nao.test_scene_labels import R_of
        s = session(sim="fake"); s.sim = "webots"
        x, y, yaw = house.ROOMS["living_room"][0]
        pos, R = (x, y, 0.51), R_of(yaw)
        tv = next(e for e in scene_labels.label_view(pos, R, 640, 480, 1.0) if e["cls"] == "tv")
        data = {"source": "nao_top_camera", "perception": "image", "model": "yolov8n", "image_width": 640,
                "image_height": 480, "detections": [{"label": "tv", "confidence": 0.8, "bbox_xyxy": tv["bbox_xyxy"]}]}
        before = s.nao.pose()
        s.nao.camera_view = mock.Mock(return_value=(b"frame", 640, 480, 1.0, pos, R))
        with mock.patch("orbit_ros.nao.camera_detection.CameraDetector.detect", return_value=data) as detect, \
             mock.patch("orbit_ros.auto_evidence.annotate_detection", return_value=None):
            r = s.robot_call("detect_objects", {})
        detect.assert_called_once_with(b"frame")
        self.assertEqual(r["status"], "ok")
        self.assertEqual(r["data"]["detections"], data["detections"])
        o = r["data"]["scene"]["objects"][0]
        self.assertEqual((o["position_source"], o["map_id"], o["position_m"]), ("map_association", tv["id"], tv["centre_world"]))
        self.assertEqual(o["room"], "living_room")
        self.assertTrue(o["observed"]); self.assertFalse(o["reached"]); self.assertTrue(o["track_id"])
        self.assertEqual(s.nao.pose(), before)

    def test_detect_objects_obeys_stop_latch(self):
        s = session(sim="fake")
        s.robot_call("stop_robot", {})
        self.assertEqual(s.robot_call("detect_objects", {})["status"], "rejected")


class TestLedControl(unittest.TestCase):
    def test_server_initializes_idle_eyes_when_backend_is_lazy(self):
        s = HumanoidSession(sim="fake", log_dir=False, memory=False)
        srv = HumanoidMcpServer(s, "test")
        with mock.patch("orbit_ros.nao.mcp_server.McpServer.serve", return_value="served"):
            self.assertEqual(srv.serve(None, None), "served")
        self.assertEqual((s.nao.leds["Face/Led/Left"], s.nao.leds["Face/Led/Right"]), (0xFF0000, 0xFF0000))
        self.assertNotIn("Ears/Led/Left", s.nao.leds)
        self.assertNotIn("Ears/Led/Right", s.nao.leds)

    def test_command_turns_on_all_leds_and_restores_their_prior_state(self):
        nao = FakeNao()
        s = HumanoidSession(sim="fake", log_dir=False, memory=False, backend=nao)
        s.load_scene("living_room")
        aux_leds = ("ChestBoard/Led", "LFoot/Led", "RFoot/Led")
        original_aux = (0x123456, 0x000000, 0x0000FF)
        for device, value in zip(aux_leds, original_aux):
            nao.set_led(device, value)
        ear_leds = ("Ears/Led/Left", "Ears/Led/Right")
        original_ears = (173, 211)
        for device, value in zip(ear_leds, original_ears):
            nao.set_led(device, value)
        srv = HumanoidMcpServer(s, "test")
        eye_leds = ("Face/Led/Left", "Face/Led/Right")
        self.assertEqual(tuple(nao.leds[name] for name in eye_leds), (0xFF0000, 0xFF0000))

        observed = []
        outcome = {"status": "ok", "message": "done"}
        def execute_walk(steps):
            observed.append(tuple(nao.leds[name] for name in (*eye_leds, *aux_leds, *ear_leds)))
            return outcome.copy()
        s._t_walk_forward = execute_walk

        for status in ("ok", "failed", "error"):
            with self.subTest(status=status):
                outcome["status"] = status
                result, is_error = srv.call_tool("walk_forward", {"steps": 1})
                self.assertEqual(result["status"], status)
                self.assertEqual(is_error, status != "ok")
                self.assertEqual(tuple(nao.leds[name] for name in eye_leds), (0xFF0000, 0xFF0000))
                self.assertEqual(tuple(nao.leds[name] for name in aux_leds), original_aux)
        self.assertEqual(observed, [(0x00FF00, 0x00FF00, 0xFFFFFF, 0xFFFFFF, 0xFFFFFF, 255, 255)] * 3)
        self.assertEqual(tuple(nao.leds[name] for name in ear_leds), original_ears)

    def test_chest_glows_when_idle_and_a_user_value_is_kept(self):
        from orbit_ros.nao.humanoid import CHEST_IDLE_GLOW
        nao = FakeNao()
        s = HumanoidSession(sim="fake", log_dir=False, memory=False, backend=nao)
        self.assertEqual(nao.leds["ChestBoard/Led"], CHEST_IDLE_GLOW)          # dark chest -> idle glow on connect
        s.command_activity(lambda: self.assertEqual(nao.leds["ChestBoard/Led"], 0xFFFFFF))
        self.assertEqual(nao.leds["ChestBoard/Led"], CHEST_IDLE_GLOW)          # restored after a command
        nao.set_led("ChestBoard/Led", 0xFF0080)
        s.command_activity(lambda: None)
        self.assertEqual(nao.leds["ChestBoard/Led"], 0xFF0080)                # the user's colour is not overwritten

    def test_partial_command_led_failure_restores_prior_state_and_skips_action(self):
        nao = FakeNao()
        s = HumanoidSession(sim="fake", log_dir=False, memory=False, backend=nao)
        aux_leds = ("ChestBoard/Led", "LFoot/Led", "RFoot/Led")
        original_aux = (0x123456, 0x000000, 0x0000FF)
        for device, value in zip(aux_leds, original_aux):
            nao.set_led(device, value)
        original_set_led = nao.set_led

        def fail_right_foot_during_activation(device, value):
            if device == "RFoot/Led" and value == 0xFFFFFF:
                return False
            return original_set_led(device, value)

        with mock.patch.object(nao, "set_led", side_effect=fail_right_foot_during_activation):
            with self.assertRaisesRegex(RuntimeError, "RFoot/Led"):
                s.command_activity(lambda: self.fail("command must not run when LEDs cannot activate"))

        self.assertEqual((nao.leds["Face/Led/Left"], nao.leds["Face/Led/Right"]), (0xFF0000, 0xFF0000))
        self.assertEqual(tuple(nao.leds[name] for name in aux_leds), original_aux)

    def test_led_calls_accept_rgb_and_blue_brightness_without_motion(self):
        s = session(sim="fake")
        before = s.nao.pose()
        srv = HumanoidMcpServer(s, "test")
        for device, value in (("ChestBoard/Led", 0xFF0080), ("Face/Led/Left", 0x00FF00),
                              ("Face/Led/Right", 0), ("Ears/Led/Left", 255),
                              ("Ears/Led/Right", 0), ("LFoot/Led", 0x0000FF),
                              ("RFoot/Led", 0xFFFFFF)):
            result, error = srv.call_tool("set_led", {"device": device, "value": value})
            self.assertFalse(error)
            self.assertEqual(result["data"]["value"], value)
            self.assertEqual(s.nao.leds[device], value)
        self.assertEqual(s.nao.pose(), before)

    def test_led_rejects_invalid_values_and_devices(self):
        s = session(sim="fake")
        for device, value in (("unknown", 1), ("ChestBoard/Led", -1),
                              ("ChestBoard/Led", 0x1000000), ("ChestBoard/Led", True),
                              ("Ears/Led/Left", 256)):
            self.assertEqual(s.robot_call("set_led", {"device": device, "value": value})["status"], "rejected")
        self.assertEqual(s.nao.leds, {"Face/Led/Left": 0xFF0000, "Face/Led/Right": 0xFF0000,
                                      "ChestBoard/Led": 0x00B4FF})            # idle chest glow, unchanged

    def test_webots_led_uses_device_and_reports_missing_device(self):
        nao = WebotsNao.__new__(WebotsNao)
        nao.sup = mock.Mock()
        nao.step = mock.Mock()
        led = mock.Mock()
        nao.sup.getDevice.return_value = led
        self.assertTrue(nao.set_led("ChestBoard/Led", 0xFF0000))
        led.set.assert_called_once_with(0xFF0000)
        nao.step.assert_called_once_with()
        led.get.return_value = 0x123456
        self.assertEqual(nao.get_led("ChestBoard/Led"), 0x123456)
        led.get.assert_called_once_with()
        nao.sup.getDevice.return_value = None
        self.assertFalse(nao.set_led("ChestBoard/Led", 0))
        self.assertIsNone(nao.get_led("ChestBoard/Led"))

    def test_missing_led_is_a_failure_not_connection_loss(self):
        s = session(sim="fake")
        with mock.patch.object(s.nao, "set_led", return_value=False):
            result = s.robot_call("set_led", {"device": "ChestBoard/Led", "value": 0})
        self.assertEqual(result["status"], "failed")
        self.assertFalse(s.restart_required)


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

    def test_transfer_requires_explicit_consent_and_webots(self):
        good = {"colour": "red", "from_table": 4, "to_table": 1, "experimental": True}
        self.assertEqual(validate_humanoid_call("transfer_chocolate_box", good, False, False), [])
        out_of_range = len(house.TABLES) + 1
        for field in ("from_table", "to_table"):
            self.assertTrue(validate_humanoid_call(
                "transfer_chocolate_box", {**good, field: out_of_range}, False, False))
        self.assertIn("experimental", " ".join(validate_humanoid_call(
            "transfer_chocolate_box", {k: v for k, v in good.items() if k != "experimental"}, False, False)))
        # same table: allowed since 8 Dec (the box goes to another free slot of that table)
        self.assertEqual(validate_humanoid_call("transfer_chocolate_box", {**good, "to_table": 4}, False, False), [])
        self.assertTrue(validate_humanoid_call("transfer_chocolate_box", {**good, "colour": "cyan"}, False, False))
        s = session(sim="fake")
        result = s.robot_call("transfer_chocolate_box", good)
        self.assertEqual(result["status"], "rejected")
        self.assertIn("Webots", result["message"])

    def test_settle_plan_lands_inside_the_pinch_reach(self):
        from orbit_ros.nao.table_manipulation import NOMINAL_F, NOMINAL_LY, SETTLE_STEPS, _robust, plan_settle

        limits = [(-2.08567, 2.08567), (-1.32645, 0.314159), (-2.08567, 2.08567), (0, 1.54462), (-1.82387, 1.82387)]
        z = house.CHOCOLATE_BOX_CENTER_Z + 0.024 - 0.306
        self.assertEqual(plan_settle(NOMINAL_F, NOMINAL_LY, z, limits), [])
        for f, ly in ((0.30, -0.10), (0.27, -0.07), (0.25, -0.15), (0.20, -0.10), (0.33, -0.04)):
            plan = plan_settle(f, ly, z, limits)
            self.assertTrue(plan, (f, ly))
            for motion in plan:
                df, dl = SETTLE_STEPS[motion]
                f, ly = f - df, ly - dl
            self.assertTrue(_robust(f, ly, z, limits), plan)

    def test_settle_front_takes_planned_short_steps_until_the_box_is_reachable(self):
        from orbit_ros.nao.table_manipulation import NOMINAL_F, NOMINAL_LY, SETTLE_STEPS, TableApproach

        s = session(sim="fake")
        target = (8.0, 4.36, 0.399)
        pose = {"x": 8.0 + NOMINAL_LY - 0.03, "y": 4.36 - NOMINAL_F - 0.06, "yaw_deg": 90.0}
        s._pose = mock.Mock(side_effect=lambda: dict(pose))
        s.nao._arm_limits = mock.Mock(return_value=[(-2.08567, 2.08567), (-1.32645, 0.314159), (-2.08567, 2.08567),
                                                    (0, 1.54462), (-1.82387, 1.82387)])
        s.nao.node = mock.Mock(getPosition=mock.Mock(return_value=[0, 0, 0.306]))

        def step(motion, **kwargs):
            df, dl = SETTLE_STEPS[motion]            # facing +y: forward is +y, left is -x
            pose["y"] += df
            pose["x"] -= dl
            return {"status": "ok"}

        s._motion = mock.Mock(side_effect=step)
        approach = TableApproach(target, (0, 0), (0, 0), 90, (), (), "forward")
        result = s._settle_front(approach, "table 4")
        self.assertEqual(result["status"], "ok", result)
        self.assertLessEqual(s._motion.call_count, 3)
        self.assertTrue(all(c.kwargs["reach_overrides"] is s.TABLE_SETTLE_REACH for c in s._motion.call_args_list))

    def test_settle_front_flags_exhaustion_when_short_side_steps_cycle(self):
        # Live sweep 2026-12-05, table 1: from (0.22, -0.128) the plan [side_left_short, side_right_short] expects a 4 mm
        # net shift, but both short side steps landed 43-44 mm, so the robot cycled between ly -0.128 and -0.171 until
        # the 16-step limit. The failure must say so, so that the transfer can retry from a fresh approach.
        from orbit_ros.nao.table_manipulation import SETTLE_STEPS, TableApproach

        s = session(sim="fake")
        target = (8.0, 4.36, 0.399)
        pose = {"x": 8.0 - 0.128, "y": 4.36 - 0.22, "yaw_deg": 90.0}
        s._pose = mock.Mock(side_effect=lambda: dict(pose))
        s.nao._arm_limits = mock.Mock(return_value=[(-2.08567, 2.08567), (-1.32645, 0.314159), (-2.08567, 2.08567),
                                                    (0, 1.54462), (-1.82387, 1.82387)])
        s.nao.node = mock.Mock(getPosition=mock.Mock(return_value=[0, 0, 0.306]))
        live = {**SETTLE_STEPS, "side_left_short": (0.0, 0.043), "side_right_short": (0.0, -0.043)}

        def step(motion, **kwargs):
            df, dl = live[motion]
            pose["y"] += df
            pose["x"] -= dl
            return {"status": "ok"}

        s._motion = mock.Mock(side_effect=step)
        result = s._settle_front(TableApproach(target, (0, 0), (0, 0), 90, (), (), "forward"), "table 1")
        self.assertEqual(result["status"], "failed", result)
        self.assertTrue(result["data"]["settle_exhausted"])
        self.assertEqual(len(result["data"]["settle_trace"]), 16)

    def test_recovery_summary_says_where_an_unverified_box_is_now(self):
        # Fix log #145, live 15 Dec plan_repair10: the box was back in its slot on table 1 but turned 37 deg; "recovered:
        # none" alone made the planner fetch another red box from table 2.
        from orbit_ros.nao.humanoid import recovery_summary
        failed = {"object": "red box of table 1", "status": "failed", "measured_after": [1, 1.08, 4.36],
                  "message": "the box was released on the table but not in its slot: turned 37.0 degrees"}
        text = recovery_summary(1, 1, [failed], [])
        self.assertTrue(text.startswith("table 1: 1 box(es) missing; recovered: none; red box of table 1 not verified"))
        self.assertIn("turned 37.0 degrees", text)
        self.assertTrue(text.endswith("it is now measured on table 1"))
        self.assertIn("off every table", recovery_summary(1, 1, [{**failed, "measured_after": [None, 0, 0]}], []))
        ok = {"object": "blue box of table 2", "status": "ok", "measured_after": [2, 9.9, 6.0], "message": "done"}
        self.assertEqual(recovery_summary(2, 1, [ok], []), "table 2: 1 box(es) missing; recovered: blue box of table 2")
        self.assertEqual(recovery_summary(2, 2, [ok], [{"object": "x"}]),
                         "table 2: 2 box(es) missing; recovered: blue box of table 2; not recovered: x")

    def test_destination_settle_exhaustion_is_retried_once_after_stepping_back(self):
        # Fix log #144, live 14 Dec plan_repair9: the settle in front of the destination ran out of steps with the box
        # held and the transfer failed at once. Now it steps back (box kept) and makes one fresh approach.
        s = session(sim="fake")
        exhausted = {"status": "failed", "message": "could not settle in front of table 1 within 16 steps",
                     "data": {"settle_trace": [(0.3, -0.1)] * 16, "settle_exhausted": True}}
        s._front_approach = mock.Mock(side_effect=[exhausted, {"status": "ok", "data": {}}])
        s._back_off = mock.Mock(return_value={"status": "ok"})
        result = s._destination_front_approach("approach", "table 1")
        self.assertEqual(result["status"], "ok")
        self.assertEqual(s._front_approach.call_count, 2)
        s._front_approach.assert_called_with("approach", "table 1")          # no raise_hand: the hand holds the box
        s._back_off.assert_called_once_with("table 1")

    def test_destination_settle_retry_is_bounded_and_only_for_exhaustion(self):
        s = session(sim="fake")
        exhausted = {"status": "failed", "message": "could not settle", "data": {"settle_exhausted": True}}
        s._front_approach = mock.Mock(return_value=exhausted)
        s._back_off = mock.Mock(return_value={"status": "ok"})
        self.assertIs(s._destination_front_approach("a", "table 3"), exhausted)
        self.assertEqual(s._front_approach.call_count, s.GRASP_ATTEMPTS)
        # any other failure (veto, fall, walk failed) is returned at once, without stepping back
        other = {"status": "failed", "message": "could not settle in front of table 3: vetoed", "data": {}}
        s._front_approach = mock.Mock(return_value=other)
        s._back_off = mock.Mock()
        self.assertIs(s._destination_front_approach("a", "table 3"), other)
        s._back_off.assert_not_called()
        # a failed step back ends the retry with the settle trace kept
        s._front_approach = mock.Mock(return_value=exhausted | {"data": {"settle_exhausted": True, "settle_trace": [1]}})
        s._back_off = mock.Mock(return_value={"status": "failed", "message": "could not step back from table 3"})
        result = s._destination_front_approach("a", "table 3")
        self.assertEqual(result["message"], "could not step back from table 3")
        self.assertEqual(result["data"]["settle_trace"], [1])
        self.assertEqual(s._front_approach.call_count, 1)

    def test_table_side_step_guard_uses_measured_motion_distance(self):
        s = session(sim="fake")
        obstacles = s.known_obstacles()
        zones = s.zones
        clearance = {"table 4": 0.24, "wall": 0.2}
        # beside table 4's east end, facing the north wall: a measured 6.5 cm side step left (toward the table end)
        # is unsafe only when it would end within the 0.24 m table clearance
        unsafe = s.guard.check("side_left", (8.70, 4.1, 90), s.room, obstacles, zones,
                               clearance, {"side_left": (0.0, 0.065)})
        safe = s.guard.check("side_left", (8.76, 4.1, 90), s.room, obstacles, zones,
                             clearance, {"side_left": (0.0, 0.065)})

        self.assertIn("table 4", unsafe)
        self.assertIsNone(safe)

    def test_follow_fails_when_a_blocked_final_waypoint_is_outside_tolerance(self):
        s = session(sim="fake")
        s._pose = mock.Mock(return_value={"x": 4.0, "y": 3.1, "yaw_deg": 0.0, "fallen": False})
        s.guard.check = mock.Mock(return_value="would come too close to the table")

        result = s._follow([(4.2, 3.1)], [], max_motions=10, arrival_tolerance=0.05)

        self.assertEqual(result["status"], "failed")
        self.assertIn("cannot safely reach the final waypoint", result["message"])

    def test_follow_turns_toward_a_blocked_final_waypoint_before_failing(self):
        # Fix log #126, live slot_layout3 9 Dec (logs/live/events.jsonl, green 1->2): 0.123 m from the pre-position of
        # table 2, heading 301.5 deg, waypoint 17.5 deg to the left; forward and forward_short were vetoed by the washing
        # machine and the transfer failed holding the box. With the real guard: turn left 20, then short steps arrive.
        s = session(sim="fake")
        s.sonar_obs, s.bumps, s.zones = [], [], []
        pose = {"x": 9.078, "y": 5.793, "yaw_deg": 301.5, "fallen": False}
        s._pose = mock.Mock(side_effect=lambda: dict(pose))
        run = []

        def fake_run(motion, trail, *args, **kwargs):
            run.append(motion)
            trail.append(motion)
            if motion in TURN_DEG:
                pose["yaw_deg"] = (pose["yaw_deg"] + TURN_DEG[motion]) % 360
            else:
                step = {"forward_short": 0.042, "forward": 0.097}[motion]
                yaw = math.radians(pose["yaw_deg"])
                pose["x"] += step * math.cos(yaw)
                pose["y"] += step * math.sin(yaw)
            return {"status": "ok"}

        s._run = mock.Mock(side_effect=fake_run)
        goal = (9.1713, 5.7134)
        self.assertIsNotNone(s.guard.check("forward_short", (9.078, 5.793, 301.5), s.room, s.known_obstacles(), []))

        result = s._follow([goal], [], max_motions=20, arrival_tolerance=0.12)

        self.assertIsNone(result)
        self.assertEqual(run[0], "turn_left_20")
        self.assertNotIn("forward", run)
        self.assertLessEqual(math.dist((pose["x"], pose["y"]), goal), 0.12)
        for motion in run[1:]:
            self.assertEqual(motion, "forward_short")
        # second live case (return_check2 9 Dec 14:41, events.jsonl): 0.142 m short of the table-3 pre-position, only
        # 9.7 deg off (rounds to no turn); forward_short vetoed by the dining table. One 20 deg turn toward it, then arrive.
        pose.update(x=3.175, y=5.119, yaw_deg=150.6)
        run.clear()
        goal = (3.0409, 5.1669)
        self.assertIsNotNone(s.guard.check("forward_short", (3.175, 5.119, 150.6), s.room, s.known_obstacles(), []))

        result = s._follow([goal], [], max_motions=20, arrival_tolerance=0.12)

        self.assertIsNone(result)
        self.assertEqual(run[0], "turn_left_20")
        # after the turn the guard itself admits the step the walk chooses (here a full step at 170.6 deg)
        self.assertIsNone(s.guard.check(run[1], (3.175, 5.119, 170.6), s.room, s.known_obstacles(), []))
        self.assertLessEqual(math.dist((pose["x"], pose["y"]), goal), 0.12)

    def test_follow_takes_a_safe_short_step_before_turning_at_the_final_waypoint(self):
        # Fix log #138, live mcp_grasp_subset3 14 Dec 17:25 UTC (return red 3->1): 0.181 m from the table-3 pre-position at
        # heading 142.9 deg the full step was vetoed by the dining table but the short step was safe. The #126 turn came
        # first, measured (3.149, 5.037, 123.8) after it, and there the short step is vetoed too: the return failed.
        s = session(sim="fake")
        s.sonar_obs, s.bumps, s.zones = [], [], []
        pose = {"x": 3.145, "y": 5.028, "yaw_deg": 142.9, "fallen": False}
        s._pose = mock.Mock(side_effect=lambda: dict(pose))
        run, goal = [], (3.032130839, 5.169793623)
        at = lambda: (pose["x"], pose["y"], pose["yaw_deg"])
        check = lambda motion: s.guard.check(motion, at(), s.room, s.known_obstacles(), [])
        self.assertIsNotNone(check("forward"))
        self.assertIsNone(check("forward_short"))

        def fake_run(motion, trail, *args, **kwargs):
            self.assertIsNone(check(motion), f"guard-vetoed {motion} at {at()}")
            run.append(motion); trail.append(motion)
            if motion == "turn_right_20" and len(run) == 1:
                pose.update(x=3.149, y=5.037, yaw_deg=123.8)                      # the live outcome of this turn
            elif motion in TURN_DEG:
                pose["yaw_deg"] = (pose["yaw_deg"] + TURN_DEG[motion]) % 360
            else:
                step, yaw = {"forward_short": 0.042, "forward": 0.097}[motion], math.radians(pose["yaw_deg"])
                pose["x"] += step * math.cos(yaw); pose["y"] += step * math.sin(yaw)
            return {"status": "ok"}

        s._run = mock.Mock(side_effect=fake_run)
        result = s._follow([goal], [], max_motions=20, arrival_tolerance=0.12)

        self.assertIsNone(result)
        self.assertEqual(run[0], "forward_short")
        self.assertLessEqual(math.dist((pose["x"], pose["y"]), goal), 0.12)

    def test_follow_sidesteps_a_blocked_straight_line_to_the_final_waypoint(self):
        # Fix log #141, live mcp_grasp_subset4 14 Dec (return and recover red 3->1): after safe short steps the robot faced
        # the table-3 pre-position (0.2 and 7 deg off), 0.148 and 0.133 m away, with the short step vetoed by the dining
        # table. The #126 turn had nothing to correct (first pose) or was vetoed (second pose), so both calls failed.
        s = session(sim="fake")
        s.sonar_obs, s.bumps, s.zones = [], [], []
        pose = {"fallen": False}
        s._pose = mock.Mock(side_effect=lambda: dict(pose))
        at = lambda: (pose["x"], pose["y"], pose["yaw_deg"])
        check = lambda motion: s.guard.check(motion, at(), s.room, s.known_obstacles(), [])
        run = []

        def fake_run(motion, trail, *args, **kwargs):
            self.assertIsNone(check(motion), f"guard-vetoed {motion} at {at()}")
            run.append(motion); trail.append(motion)
            if motion in TURN_DEG:
                pose["yaw_deg"] = (pose["yaw_deg"] + TURN_DEG[motion]) % 360
            else:
                step, yaw = {"forward_short": 0.042, "forward": 0.097}[motion], math.radians(pose["yaw_deg"])
                pose["x"] += step * math.cos(yaw); pose["y"] += step * math.sin(yaw)
            return {"status": "ok"}

        s._run = mock.Mock(side_effect=fake_run)
        for start, goal in (((3.259, 5.106, 145.4), (3.1373461216, 5.1906808694)), ((3.262, 5.222, 179.2), (3.13, 5.24))):
            with self.subTest(start=start):
                pose.update(x=start[0], y=start[1], yaw_deg=start[2]); run.clear()
                self.assertIsNotNone(check("forward_short"))
                result = s._follow([goal], [], max_motions=20, arrival_tolerance=0.12)
                self.assertIsNone(result)
                self.assertEqual(run, ["turn_left_20", "forward_short"])
                self.assertLessEqual(math.dist((pose["x"], pose["y"]), goal), 0.12)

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

    def test_walk_path_replans_without_reducing_motion_budget_below_used_motions(self):
        s = session("kitchen", sim="fake", memory=False)
        pose = s._pose()
        goal = (pose["x"] + 0.5, pose["y"])
        path = [(pose["x"], pose["y"]), goal]
        limits = []

        def follow(waypoints, trail, **kwargs):
            limits.append(kwargs["max_motions"])
            if len(limits) == 1:
                trail.extend(["forward"] * 124)
                return {"status": "failed", "message": "blocked"}
            return None

        with mock.patch.object(s, "_plan", return_value=path), \
             mock.patch.object(s, "_follow", side_effect=follow):
            result = s._walk_path(goal, "test target")

        self.assertEqual(result["status"], "ok", result)
        self.assertEqual(limits[0], 120)
        self.assertGreaterEqual(limits[1], 124 + 120)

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
        nao.set_pose(4.900, 1.100, 68.5)            # between the armchair corner and table 2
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

    # go_to_object distance="view" (live 8 Dec, yolo_live_20261208T033715Z: from the near spot the top camera saw only
    # upholstery or one face of most furniture and YOLO recognised 2 of 8 items)
    def test_view_distance_fits_the_item_in_the_top_camera(self):
        hh = math.radians(60.95) / 2
        d = HumanoidSession.view_distance(1.8, 0.8)                   # the sofa's width across the line of sight
        self.assertGreaterEqual(d, (1.8 / 2) / math.tan(math.radians(61.0) / 2))
        self.assertGreaterEqual(HumanoidSession.view_distance(0.3, 0.3), 1.1)   # small items: the foot is still in view
        self.assertLessEqual(HumanoidSession.view_distance(9.0, 3.0), HumanoidSession.VIEW_MAX_FROM_FACE_M)
        self.assertGreater(hh, 0)

    def test_view_spot_is_far_enough_in_the_room_and_not_hidden(self):
        s = session("living_room")
        spots = {}
        for name in ("sofa", "armchair", "television", "fridge", "bed", "toilet", "dining table"):
            found = s._object_view_spot(name)
            self.assertIsNotNone(found, name)
            (gx, gy), item, view = found
            spots[name] = (gx, gy)
            self.assertEqual(house.room_of(gx, gy), house.room_of(item["x"], item["y"]), name)
            self.assertFalse(house.blocks_view(gx, gy, item["x"], item["y"]), name)
            self.assertFalse(s._view_occluded(gx, gy, item), name)
            self.assertLessEqual(view["shortfall_m"], 0.3, name)
            near = s._object_spot(name)[0]
            self.assertGreater(math.hypot(gx - item["x"], gy - item["y"]),
                               math.hypot(near[0] - item["x"], near[1] - item["y"]), name)   # farther than the near spot
        self.assertNotEqual(spots["sofa"], spots["armchair"])        # footprint() would merge the two touching pieces
        tv = next(i for i in house.ITEMS if i["label"] == "television")
        self.assertLess(spots["television"][1], tv["y"] - 0.8)       # in front of the screen, not beside its edge

    def test_occlusion_by_a_neighbour_but_not_by_the_stand(self):
        sofa = next(i for i in house.ITEMS if i["label"] == "sofa")
        arm = next(i for i in house.ITEMS if i["label"] == "armchair")
        behind_arm = (arm["x"] + 1.5 * (arm["x"] - sofa["x"]), arm["y"] + 1.5 * (arm["y"] - sofa["y"]))
        self.assertTrue(HumanoidSession._view_occluded(*behind_arm, sofa))
        tv = next(i for i in house.ITEMS if i["label"] == "television")
        self.assertFalse(HumanoidSession._view_occluded(tv["x"], tv["y"] - 1.5, tv))      # the TV stand is its support

    def test_go_to_object_view_walks_to_the_viewing_spot_and_faces_the_item(self):
        s = session("living_room")
        r = s.robot_call("go_to_object", {"name": "sofa", "distance": "view"})
        self.assertEqual(r["status"], "ok", r["message"])
        sofa = next(i for i in house.ITEMS if i["label"] == "sofa")
        p = r["data"]
        self.assertGreater(math.hypot(p["x"] - sofa["x"], p["y"] - sofa["y"]), 1.8)
        self.assertIn("viewing distance", r["message"])
        self.assertEqual(r["data"]["view"]["shortfall_m"], 0.0)
        b = (math.degrees(math.atan2(sofa["y"] - p["y"], sofa["x"] - p["x"])) - p["yaw_deg"] + 180) % 360 - 180
        self.assertLessEqual(abs(b), 10.5)
        near = s.robot_call("go_to_object", {"name": "sofa"})          # default unchanged: the near spot
        self.assertEqual(near["status"], "ok", near["message"])
        self.assertNotIn("view", near["data"])
        bad = s.robot_call("go_to_object", {"name": "sofa", "distance": "far"})
        self.assertEqual(bad["status"], "rejected")

    # box confirmation with both head cameras by projection (live 8 Dec, return_rerun_20261208: the top-camera bearing
    # check failed at 0.46 m with the box on the table)
    @staticmethod
    def _camera_stub(red_in):
        import io
        from PIL import Image, ImageDraw

        class Cams(FakeNao):
            calls = []
            def camera_view(self, name="CameraTop"):
                self.calls.append(name)
                img = Image.new("RGB", (640, 480), (90, 90, 90))
                if name in red_in:
                    u, v = red_in[name]
                    ImageDraw.Draw(img).rectangle([u - 13, v - 13, u + 13, v + 13], fill=(220, 20, 20))
                buf = io.BytesIO(); img.save(buf, "PNG")
                # camera at (0, 0, 0.5) looking along world +x (identity orientation), 61 deg horizontal view
                return buf.getvalue(), 640, 480, math.radians(61.0), (0.0, 0.0, 0.5), (1, 0, 0, 0, 1, 0, 0, 0, 1)
        return Cams

    def test_box_confirmed_by_the_bottom_camera_at_its_projected_pixel(self):
        f = 320 / math.tan(math.radians(30.5))
        expect = (0.5, 0.0, 0.375)
        px = (320, 240 + f * 0.125 / 0.5)                                 # where the box centre projects
        s = HumanoidSession(log_dir=False, backend=self._camera_stub({"CameraBottom": px})()); s.load_scene("living_room")
        box = next(b for b in house.CHOCOLATE_BOXES if b["colour"] == "red")
        r = s._confirm_box_by_projection("red", box["table"], expect)
        self.assertIsNotNone(r)
        self.assertEqual(r["status"], "ok"); self.assertIn("bottom camera", r["message"])
        self.assertEqual(s.selected_box["camera"], "CameraBottom")
        self.assertEqual([c["result"] for c in r["data"]["checks"]],
                         ["no blob of the box's size at the projected pixel", "confirmed"])

    def test_a_blob_away_from_the_projected_box_is_not_accepted(self):
        s = HumanoidSession(log_dir=False, backend=self._camera_stub({"CameraTop": (100, 100), "CameraBottom": (600, 60)})())
        s.load_scene("living_room")                                       # red, but elsewhere in both images
        box = next(b for b in house.CHOCOLATE_BOXES if b["colour"] == "red")
        self.assertIsNone(s._confirm_box_by_projection("red", box["table"], (0.5, 0.0, 0.375)))
        self.assertEqual([c["result"] for c in s._projection_checks],
                         ["no blob of the box's size at the projected pixel"] * 2)

    def test_go_to_table_walks_from_source_table_to_target(self):
        nao = SpyNao(self); s = HumanoidSession(log_dir=False, backend=nao)
        s.load_scene("living_room"); nao.session = s
        result = s.robot_call("go_to_table", {"table": 3, "from_table": 2})
        self.assertEqual(result["status"], "ok", result["message"])
        self.assertIn("from table 2 to the front of table 3", result["message"])
        self.assertTrue(nao.played)
        target = next(item for item in house.TABLES if item[0] == 3)
        self.assertLess(math.hypot(nao.x - target[2], nao.y - target[3]), 1.6)

    def test_living_room_table_keeps_cross_house_bookshelf_route_open(self):
        s = session("bathroom")
        result = s.robot_call("go_to_object", {"name": "bookshelf"})
        self.assertEqual(result["status"], "ok", result["message"])
        self.assertEqual(result["data"]["room"], "living_room")

    def test_choose_box_colour_uses_camera_pixels_and_visible_table_bearing(self):
        s = session("living_room")
        _, _, tx, ty = next(t for t in house.TABLES if t[0] == 2)
        s.nao.set_pose(tx - 1.1, ty, 0)            # 1.1 m west of table 2, facing it (bearing 0)
        image = {"source": "nao_top_camera", "perception": "image", "method": "colour segmentation",
                 "image_width": 160, "image_height": 120,
                 "detections": [{"colour": "red", "bbox_xyxy": [74, 54, 86, 66],
                                 "pixel_area": 144, "fill_ratio": 1.0}]}
        with mock.patch.object(s.nao, "camera_png", return_value=b"camera frame"), \
             mock.patch("orbit_ros.nao.camera_detection.CameraDetector.detect_box_colours", return_value=image) as detect:
            result = s.robot_call("choose_box_colour", {"colour": "red", "table": 2})
        detect.assert_called_once_with(b"camera frame", ("red",))
        self.assertEqual(result["status"], "ok", result["message"])
        self.assertEqual(result["data"]["selected"]["colour"], "red")
        self.assertEqual(result["data"]["selected"]["table"], 2)
        self.assertEqual(result["data"]["perception"], "image")
        self.assertEqual(result["data"]["selected"]["bbox_xyxy"], [74, 54, 86, 66])
        self.assertEqual(s.selected_box, result["data"]["selected"])

    def test_load_scene_after_stop_releases_a_held_box_instead_of_locking(self):
        s = session("living_room")
        s._carry_state, s._carry_monitor = {"record": {}, "colour": "red", "from_table": 1}, lambda: None
        self.assertEqual(s.load_scene("kitchen")["status"], "rejected")      # still held and retryable: refuse
        s.robot_call("stop_robot", {})
        out = s.load_scene("kitchen")                                          # stopped: reset is the only way out
        self.assertNotIn("status", out)
        self.assertIsNone(s._carry_state); self.assertIsNone(s._carry_monitor)

    def test_choose_box_colour_requires_a_visible_camera_detection(self):
        s = session("living_room")
        self.assertEqual(s.robot_call("choose_box_colour", {"colour": "red"})["status"], "failed")
        _, _, tx, ty = next(t for t in house.TABLES if t[0] == 2)
        s.nao.set_pose(tx - 1.1, ty, 0)            # 1.1 m west of table 2, facing it (bearing 0)
        empty = {"image_width": 160, "image_height": 120, "method": "colour segmentation", "detections": []}
        with mock.patch.object(s.nao, "camera_png", return_value=b"camera frame"), \
             mock.patch("orbit_ros.nao.camera_detection.CameraDetector.detect_box_colours", return_value=empty):
            result = s.robot_call("choose_box_colour", {"colour": "red", "table": 2})
        self.assertEqual(result["status"], "failed")
        self.assertIn("no visible red", result["message"])
        self.assertIsNone(s.selected_box)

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
        self.assertEqual(s.nao.brush_mode, "off")
        self.assertEqual(s.cleaning["mode"], "mop")
        self.assertIn("kitchen", s.clean_status()["rooms"])
        self.assertIn("coverage", r["data"])
        self.assertTrue(s._verify(s.last_task)["passed"])

    def test_quick_house_cleaning_adds_offset_rows_until_tables_meet_coverage(self):
        s = session("living_room")
        result = s.robot_call("clean_house", {"pattern": "quick"})
        self.assertEqual(result["status"], "ok", result["message"])
        self.assertTrue(all(report["ok"] for report in result["data"]["coverage"]["rooms"].values()))
        self.assertTrue(s._verify(s.last_task)["passed"])

    def test_full_house_cleaning_adds_offset_rows_until_tables_meet_coverage(self):
        s = session("living_room")
        result = s.robot_call("clean_house", {"pattern": "full"})
        self.assertEqual(result["status"], "ok", result["message"])
        self.assertTrue(all(report["ok"] for report in result["data"]["coverage"]["rooms"].values()))
        self.assertTrue(s._verify(s.last_task)["passed"])

    def test_clean_switches_between_physical_vacuum_and_mop_modes(self):
        s = session()
        vacuum = s.robot_call("clean", {"mode": "vacuum"})
        self.assertEqual(vacuum["status"], "ok")
        self.assertIn("vacuum brush", vacuum["message"])
        self.assertEqual(s.nao.brush_mode, "off")
        self.assertEqual(s.nao.played, [])
        mop = s.robot_call("clean", {"mode": "mop"})
        self.assertEqual(mop["status"], "ok")
        self.assertIn("mop brush", mop["message"])
        self.assertEqual(s.nao.brush_mode, "off")
        self.assertEqual(s.clean_status()["mode"], "mop")
        self.assertEqual(s.nao.played, [])

    def test_attachment_active_only_during_cleaning_and_not_patrol(self):
        s = session()
        self.assertEqual(s.nao.brush_mode, "off")
        observed = []
        def sweep(room, pattern):
            observed.append((s.nao.brush_mode, s.cleaning["active"]))
            return {"status": "failed", "message": "test interruption"}
        with mock.patch.object(s, "_sweep_room", side_effect=sweep):
            result = s.robot_call("clean_house", {"mode": "vacuum"})
        self.assertEqual(result["status"], "failed")
        self.assertEqual(observed, [("vacuum", True)])
        self.assertEqual(s.nao.brush_mode, "off")
        self.assertFalse(s.cleaning["active"])
        with mock.patch.object(s.nao, "set_brush_mode", wraps=s.nao.set_brush_mode) as set_mode:
            patrol = s.robot_call("patrol_rooms", {"rooms": ["living_room"]})
        self.assertEqual(patrol["status"], "ok")
        self.assertEqual(s.nao.brush_mode, "off")
        set_mode.assert_not_called()

    def test_attachment_is_hidden_on_cleaning_exception(self):
        s = session()
        with mock.patch.object(s, "_brush_pass", side_effect=RuntimeError("test failure")):
            result = s.robot_call("clean", {"mode": "mop"})
        self.assertEqual(result["status"], "error")
        self.assertEqual(s.nao.brush_mode, "off")
        self.assertFalse(s.cleaning["active"])

    def test_planned_cleaning_activates_and_hides_attachment(self):
        s = session()
        node = s._node(1, {"room": "living_room", "do": "clean"}, "quick", s._pose())
        with mock.patch.object(s, "_sweep_room") as sweep:
            sweep.side_effect = lambda room, pattern: (
                self.assertEqual(s.nao.brush_mode, "vacuum") or
                {"status": "failed", "message": "test interruption"}
            )
            result = s._do_step(node)
        self.assertEqual(result["status"], "failed")
        self.assertEqual(s.nao.brush_mode, "off")
        self.assertFalse(s.cleaning["active"])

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

    def test_full_clean_is_one_row_pass_then_edge_pass_then_gap_fill(self):
        # Full rows are one plate width apart: another offset row pass would add nothing; what rows leave is along the
        # walls (edge pass) and beside furniture (gap fill). The quick pattern still adds offset passes until its target.
        s = session("kitchen")
        s.cleaning.setdefault("swept", []).append("kitchen")
        calls, order = [], []
        s._t_go_to_room = lambda room: {"status": "ok", "message": "already in room"}
        s._sweep_room = lambda room, pattern, offset=0.0: calls.append((room, pattern, offset))
        s._edge_pass = lambda room: order.append(("edge", room))
        s._fill_gaps = lambda room: order.append(("gaps", room))
        r = s.robot_call("clean_room", {"room": "kitchen", "pattern": "full"})
        self.assertEqual(r["status"], "failed")                        # nothing really swept by the stand-ins
        self.assertEqual(calls, [("kitchen", "full", 0.0)])
        self.assertEqual(order, [("edge", "kitchen"), ("gaps", "kitchen")])
        calls.clear(); order.clear()
        s.robot_call("clean_room", {"room": "kitchen", "pattern": "quick"})
        self.assertEqual([call[2] for call in calls],
                         [0.0, *(SWEEP_SPACING["quick"] * fraction for fraction in (0.5, 0.25, 0.875, 0.375))])
        self.assertEqual(order, [])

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
        box = {"label": "box", "x": 4.7, "y": 5.9, "sx": 0.3, "sy": 0.3}         # in the kitchen, not on the map
        nao = SpyNao(self, extra_obstacles=[box]); s = HumanoidSession(log_dir=False, backend=nao); s.load_scene("kitchen"); nao.session = s
        s.nao.set_pose(3.6, 5.5, 40)
        r = s.robot_call("go_to", {"x": 5.4, "y": 6.8})
        self.assertEqual(r["status"], "ok", r["message"]); self.assertTrue(s.bumps or s.sonar_obs)
        self.assertTrue(all(abs(b["x"] - 4.7) < 0.5 and abs(b["y"] - 5.9) < 0.5 for b in s.bumps + s.sonar_obs))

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
        self.assertEqual(tools["go_to_object"]["inputSchema"]["properties"]["distance"]["enum"], ["near", "view"])
        self.assertNotIn("distance", tools["go_to_object"]["inputSchema"].get("required", []))
        self.assertIn("turn_to_object", tools)
        self.assertEqual(set(tools["go_to_table"]["inputSchema"]["properties"]["table"].keys()), {"type", "minimum", "maximum", "description"})
        self.assertEqual(set(tools["choose_box_colour"]["inputSchema"]["properties"]["colour"]["enum"]), set(house.CHOCOLATE_COLOURS))
        self.assertIn("top-camera image", tools["choose_box_colour"]["description"])
        transfer = tools["transfer_chocolate_box"]
        self.assertEqual(set(transfer["inputSchema"]["properties"]["colour"]["enum"]), set(house.CHOCOLATE_COLOURS))
        self.assertIn("experimental", transfer["inputSchema"]["required"])
        self.assertIn("physically grasp", transfer["description"])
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

    def test_unknown_sim_is_rejected(self):
        p = subprocess.run([sys.executable, SERVER, "--robot", "nao", "--sim", "unknown", "--print-config"], capture_output=True, text=True, timeout=60, cwd=ROOT)
        self.assertNotEqual(p.returncode, 0); self.assertIn("invalid choice", p.stderr)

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
    """Diagnostic tool: reports the direct transport, the controller endpoint and simulator health, read-only."""
    def test_reports_direct_transport(self):
        s = HumanoidSession(sim="fake", log_dir=False)
        cs = s.connection_status()
        self.assertEqual(cs["transport"], "in-process (direct)")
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
        from orbit_ros import ports
        with mock.patch.dict(os.environ, {}, clear=False), mock.patch.object(ports, "read_runtime", return_value=None):
            os.environ.pop("WEBOTS_CONTROLLER_URL", None); os.environ.pop("ORBIT_WEBOTS_PORT", None)
            s = HumanoidSession(sim="webots", log_dir=False)
            cs = s.connection_status()
        self.assertEqual(cs["controller_port"], 21235)
        self.assertIn(":21235/", cs["controller_url"])
        self.assertFalse(cs["connected"])                        # backend not built, so not connected
        self.assertIsNone(s._backend)                            # a status read must never trigger a Webots connection

    def test_webots_status_and_watchdog_follow_the_configured_controller_port(self):
        # An experiment Webots on port 1238 must be watched and reported on 1238, not on the default 21235 (where another
        # Webots may be restarted without affecting this session).
        from orbit_ros.nao import humanoid
        with mock.patch.dict(os.environ, {"WEBOTS_CONTROLLER_URL": "tcp://127.0.0.1:1238/orbit_nao"}):
            s = HumanoidSession(sim="webots", log_dir=False)
            cs = s.connection_status()
            self.assertEqual(cs["controller_port"], 1238)
            self.assertIn(":1238/", cs["controller_url"])
            netstat = ("  TCP    0.0.0.0:21235  0.0.0.0:0   LISTENING   111\n"
                       "  TCP    0.0.0.0:1238   0.0.0.0:0   LISTENING   222\n")
            with mock.patch("subprocess.run", return_value=mock.Mock(stdout=netstat)), \
                 mock.patch.object(humanoid.os, "name", "nt"):
                self.assertEqual(humanoid.HumanoidSession._controller_owner_pid(), 222)
                self.assertEqual(humanoid.HumanoidSession._controller_owner_pid(21235), 111)

    def test_closed_webots_requires_a_fresh_process_instead_of_a_blocking_call(self):
        # Live 6 Dec 2026 (port_isolation_live): Webots was closed, nobody listened on the port any more and the old
        # check returned early; the next status read called into the controller library, which waited for ever.
        from orbit_ros.nao import humanoid
        s = HumanoidSession(sim="webots", log_dir=False, memory=False)
        s._backend = mock.Mock(); s._webots_owner_pid = 4242
        with mock.patch.object(humanoid.HumanoidSession, "_controller_owner_pid", return_value=None),              mock.patch("psutil.pid_exists", return_value=False):
            cs = s.connection_status()
        self.assertTrue(cs["recovery_required"]); self.assertFalse(cs["connected"])
        self.assertIn("Webots closed", cs["detail"])
        s2 = HumanoidSession(sim="webots", log_dir=False, memory=False)
        s2._backend = mock.Mock(); s2._webots_owner_pid = 4242
        with mock.patch.object(humanoid.HumanoidSession, "_controller_owner_pid", return_value=None),              mock.patch("psutil.pid_exists", return_value=True):        # e.g. netstat failed once: Webots still there
            s2._refresh_webots_owner()
        self.assertFalse(s2.restart_required)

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
        # the lookup failed while the attached Webots still runs (its closing is covered by
        # test_closed_webots_requires_a_fresh_process_instead_of_a_blocking_call)
        with mock.patch.object(s, "_controller_owner_pid", return_value=None), mock.patch("psutil.pid_exists", return_value=True):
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

    def test_connection_status_during_loss_is_graceful(self):
        # The FAKE backend has no real link to lose, so it stays connected=True by design; the Webots-only disconnect probe
        # (sup.getSelf()) reporting connected=False is covered by the live Webots fault test (see benchmarks/reports/RELIABILITY_REPORT.md).
        # What must hold for every backend: connection_status never raises.
        s = session("living_room", sim="fake")
        self._kill_backend(s)
        cs = s.connection_status()                         # must not raise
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
        active_leds = []
        aux_leds = ("ChestBoard/Led", "LFoot/Led", "RFoot/Led")
        original_aux = (0x123456, 0x000000, 0x0000FF)
        for device, value in zip(aux_leds, original_aux):
            s.nao.set_led(device, value)
        ear_leds = ("Ears/Led/Left", "Ears/Led/Right")
        original_ears = (0, 0)

        def wait_for_cancel(tool, args):
            calls.append((tool, args))
            active_leds.append(tuple(s.nao.leds[name] for name in
                                     ("Face/Led/Left", "Face/Led/Right", *aux_leds, *ear_leds)))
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
        self.assertEqual(active_leds, [(0x00FF00, 0x00FF00, 0xFFFFFF, 0xFFFFFF, 0xFFFFFF, 255, 255)])
        self.assertEqual((s.nao.leds["Face/Led/Left"], s.nao.leds["Face/Led/Right"]), (0x00FF00, 0x00FF00))
        self.assertEqual(tuple(s.nao.leds[name] for name in aux_leds), (0xFFFFFF, 0xFFFFFF, 0xFFFFFF))
        self.assertEqual(tuple(s.nao.leds[name] for name in ear_leds), (255, 255))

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
        self.assertEqual((s.nao.leds["Face/Led/Left"], s.nao.leds["Face/Led/Right"]), (0xFF0000, 0xFF0000))
        self.assertEqual(tuple(s.nao.leds[name] for name in aux_leds), original_aux)
        self.assertEqual(tuple(s.nao.leds[name] for name in ear_leds), original_ears)

    def test_async_plan_and_execute_uses_task_lifecycle_without_external_provider(self):
        s = session()
        server = HumanoidMcpServer(s, "test")
        planned = []
        active_leds = []
        def plan(name, args):
            planned.append((name, args))
            active_leds.append((s.nao.leds["Face/Led/Left"], s.nao.leds["Face/Led/Right"]))
            return {"status": "ok", "result": {"success": True}}, False
        server._metatool = plan
        accepted, is_error = server.call_tool(
            "start_task", {"tool": "plan_and_execute", "arguments": {"instruction": "go to the kitchen"}})
        self.assertFalse(is_error)
        server._task_threads[accepted["task_id"]].join(1)
        final, is_error = server.call_tool("get_task_status", {"task_id": accepted["task_id"]})
        self.assertFalse(is_error)
        self.assertEqual(final["status"], "succeeded")
        self.assertEqual(planned, [("plan_and_execute", {"instruction": "go to the kitchen"})])
        self.assertEqual(active_leds, [(0x00FF00, 0x00FF00)])
        self.assertEqual((s.nao.leds["Face/Led/Left"], s.nao.leds["Face/Led/Right"]), (0xFF0000, 0xFF0000))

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
        self.assertEqual((s.nao.leds["Face/Led/Left"], s.nao.leds["Face/Led/Right"]), (0x00FF00, 0x00FF00))
        server.call_tool("cancel_task", {})
        release.set()
        server._task_threads[accepted["task_id"]].join(1)

        final, is_error = server.call_tool("get_task_status", {"task_id": accepted["task_id"]})
        self.assertFalse(is_error)
        self.assertEqual(final["status"], "failed")
        self.assertEqual(final["result"]["message"], "controller disconnected")
        self.assertEqual((s.nao.leds["Face/Led/Left"], s.nao.leds["Face/Led/Right"]), (0xFF0000, 0xFF0000))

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


class TestSurveyStand(unittest.TestCase):
    """live 8 Dec (box_routes): after placing a box the robot stood 0.17 m past table 2's viewing stand (a walk arrives
    within 0.3 m), and the survey picture lost slots 3-7. The census now steps back to the stand first."""

    def test_census_steps_back_to_the_viewing_stand_when_too_close(self):
        s = session("bathroom", sim="fake", log_dir=False, memory=False)
        (sx, sy), yaw = s._table_front(2)
        s.nao.set_pose(sx + 0.20, sy, yaw)                  # 0.20 m past the stand, facing table 2
        self.assertAlmostEqual(s._stand_depth(2), 0.20, places=3)
        r = s._back_to_table_stand(2)
        self.assertGreaterEqual(r["steps_back"], 1)
        self.assertLessEqual(r["past_stand_after_m"], s.STAND_TOO_CLOSE_M)
        self.assertAlmostEqual(s._pose()["yaw_deg"] % 360, yaw % 360, places=1)

    def test_no_step_when_at_or_behind_the_stand(self):
        s = session("bathroom", sim="fake", log_dir=False, memory=False)
        (sx, sy), yaw = s._table_front(2)
        s.nao.set_pose(sx - 0.10, sy, yaw)                  # 0.10 m behind the stand: already far enough
        self.assertEqual(s._back_to_table_stand(2)["steps_back"], 0)

    def test_census_side_steps_onto_the_row_centre_line(self):
        # live 8 Dec: the robot stood to one side of table 1 and slot 0 (red) was outside the survey picture
        s = session("living_room", sim="fake", log_dir=False, memory=False)
        (sx, sy), yaw = s._table_front(1)                    # table 1: facing +y (90 deg); left is -x
        s.nao.set_pose(sx + 0.25, sy, yaw)                   # 0.25 m to the right of the stand
        depth, lateral = s._stand_offset(1)
        self.assertAlmostEqual(lateral, -0.25, places=3)
        r = s._back_to_table_stand(1)
        self.assertGreaterEqual(r["side_steps"], 1)
        self.assertLessEqual(abs(r["lateral_after_m"]), s.STAND_LATERAL_M)

    def test_row_bearing_points_at_the_slot_row_centre_not_the_table_centre(self):
        # table 3: the row's centre is 4.5 cm off the table centre (the badge); from the stand it lies ~4 deg to the right
        s = session("kitchen", sim="fake", log_dir=False, memory=False)
        (sx, sy), yaw = s._table_front(3)
        s.nao.set_pose(sx, sy, yaw)
        b = s._row_bearing(3)
        self.assertLess(b, -3.0); self.assertGreater(b, -5.5)
        self.assertEqual(s._row_aim_deg(3), 0.0)              # no head joints in the fake: never turned

    def test_slots_outside_the_first_picture_are_judged_from_a_head_turned_second_one(self):
        # live 8 Dec: end slots fell at or past the frame edge and placed boxes went "unconfirmed"; a slot not inside the
        # first picture now gets a second picture with the head turned toward it
        import io
        from PIL import Image, ImageDraw
        from orbit_ros.nao.vision_nav import project_point
        t2 = next(item for item in house.ITEMS if item["label"] == "table 2")
        slot_xy = [house.table_slot_xy(t2, o) for o in house.TABLE_BOX_SLOTS]
        layout = {0: (217, 20, 20), 1: (25, 64, 230), 2: (20, 158, 46), 3: (250, 128, 20), 4: (140, 38, 184),
                  5: (247, 217, 20), 7: (217, 20, 20)}
        names = {0: "red", 1: "blue", 2: "green", 3: "orange", 4: "purple", 5: "yellow", 7: "red"}
        HFOV = math.radians(40.0)                                      # narrower than the real 61 deg: one picture is not enough

        class Cam(FakeNao):
            head = 0.0
            shots = []
            def move_joints(self, targets, duration, stopped, allow_contact_stop=False, monitor=None):
                self.head = targets.get("HeadYaw", self.head); return {"status": "ok"}
            def camera_view(self, name="CameraTop"):
                x, y, yaw, _ = self.pose()
                a = math.radians(yaw) + self.head
                R = (math.cos(a), -math.sin(a), 0, math.sin(a), math.cos(a), 0, 0, 0, 1)
                pos = (x, y, 0.51)
                img = Image.new("RGB", (640, 480), (200, 200, 200)); dr = ImageDraw.Draw(img)
                for k, rgb in layout.items():
                    uv = project_point(pos, R, (*slot_xy[k], house.CHOCOLATE_BOX_CENTER_Z), 640, 480, HFOV)
                    if uv: dr.rectangle([uv[0] - 12, uv[1] - 14, uv[0] + 12, uv[1] + 14], fill=rgb)
                buf = io.BytesIO(); img.save(buf, "PNG"); self.shots.append(round(math.degrees(self.head), 1))
                return buf.getvalue(), 640, 480, HFOV, pos, R

        s = HumanoidSession(log_dir=False, backend=Cam()); s.load_scene("bathroom")
        (sx, sy), yaw = s._table_front(2)
        s.nao.set_pose(sx, sy, yaw)
        s.sim = "webots"                                               # head turns are used only with Webots joints
        s._walk_to_table_front = lambda n: {"status": "ok"}
        s._back_to_table_stand = lambda n: {}
        r = s._table_camera_census(2, list(house.CHOCOLATE_COLOURS))
        self.assertEqual(r["status"], "ok")
        d = r["data"]
        self.assertGreaterEqual(len(d["pictures"]), 2)
        self.assertEqual(d["slots_not_in_view"], [])
        got = {x["slot"]: x["colour"] for x in d["seen"]}
        self.assertEqual(got, names)                                   # every box, each slot judged from one picture
        self.assertEqual(len(d["seen"]), len(names))                   # no slot counted twice
        self.assertEqual(s.nao.head, 0.0)                              # head turned back
