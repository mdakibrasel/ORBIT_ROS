"""Pickup stance yaw (fix log #117): the box is picked up from a stance turned so that it meets the fingers at the angle
at which every measured grasp held."""
import math
import unittest

from orbit_ros.nao import house
from orbit_ros.nao.humanoid import HumanoidSession
from orbit_ros.nao.table_manipulation import (PICKUP_BOX_YAW_BAND_DEG, PICKUP_BOX_YAW_DEG, REACH_F, REACH_LY, facing_yaw,
                                              find_approach, fold_yaw_deg, pickup_yaw_offset, robot_frame)
from tests.nao.test_placement_yaw import LIMITS, POSITIONS, TABLES

# Every grasp with diagnostics before 9 Dec 08:00 on the original closing loop (#110 rows excluded; one row per
# attempt): (held, box yaw relative to the measured robot heading at the grasp, folded). Sources: logs/live/events.jsonl,
# route_rerun_20261209T002859Z, slot_layout_20261209T021109Z (grasp_attempts.json).
MEASURED = ((True, -43.3), (True, -37.0), (True, -34.3), (True, -31.7), (True, -28.0), (True, -26.1), (True, -24.5),
            (True, -20.2), (True, -18.2), (False, -8.6), (True, -8.5), (True, -5.4), (True, -4.8), (False, -2.1),
            (True, -1.5), (False, -1.4), (True, 1.1), (True, 7.3), (False, 9.9), (True, 10.1), (False, 12.3),
            (True, 39.0))


class MeasuredGraspsTest(unittest.TestCase):
    def test_target_band_lies_inside_the_range_that_always_held(self):
        held_turned = [rel for ok, rel in MEASURED if -45 < rel < -15]
        self.assertTrue(all(ok for ok, rel in MEASURED if -45 < rel < -15))
        self.assertEqual(len(held_turned), 9)
        lo, hi = PICKUP_BOX_YAW_DEG - PICKUP_BOX_YAW_BAND_DEG, PICKUP_BOX_YAW_DEG + PICKUP_BOX_YAW_BAND_DEG
        self.assertGreaterEqual(lo, min(held_turned))
        self.assertLessEqual(hi, max(held_turned))
        square = [ok for ok, rel in MEASURED if abs(rel) <= 13]
        self.assertEqual((sum(square), len(square)), (7, 12))      # the case the fix removes


class PickupYawOffsetTest(unittest.TestCase):
    def test_turned_stance_brings_every_box_yaw_to_the_target(self):
        for n, table in TABLES.items():
            f = facing_yaw(table)
            for rel in [r / 2 for r in range(-90, 91)]:
                off = pickup_yaw_offset(table, f + rel)
                self.assertLessEqual(abs(off), 45.0)
                after = fold_yaw_deg(rel - off)
                self.assertLessEqual(abs(fold_yaw_deg(after - PICKUP_BOX_YAW_DEG)), PICKUP_BOX_YAW_BAND_DEG + 1e-9,
                                     (n, rel, off))

    def test_box_square_to_the_table_gets_the_full_turn(self):
        for n, table in TABLES.items():
            f = facing_yaw(table)
            for box_yaw in (f, f + 90, f - 90, f + 180):
                self.assertAlmostEqual(pickup_yaw_offset(table, box_yaw), -PICKUP_BOX_YAW_DEG, msg=(n, box_yaw))

    def test_box_already_in_the_band_keeps_the_square_stance(self):
        for n, table in TABLES.items():
            f = facing_yaw(table)
            for rel in (-42.0, -32.0, -22.0, 58.0):
                self.assertEqual(pickup_yaw_offset(table, f + rel), 0.0, (n, rel))

    def test_heading_noise_of_the_settle_stays_inside_the_held_range(self):
        # the settle leaves the heading within 11 deg; the band centre plus that stays in -43..-21 (held 10 of 10: -43..-18)
        self.assertGreaterEqual(PICKUP_BOX_YAW_DEG - 11.0, -43.3)
        self.assertLessEqual(PICKUP_BOX_YAW_DEG + 11.0, -18.2)


class HomeBoxTurnedStanceTest(unittest.TestCase):
    def test_turned_pickup_stance_reaches_home_boxes(self):
        boxes = [it for it in house.ITEMS if it["label"].endswith("chocolate box")]
        found, total = 0, 0
        for box in boxes:
            table = next((t for t in TABLES.values() if abs(box["x"] - t["x"]) < t["sx"] / 2 + 0.05
                          and abs(box["y"] - t["y"]) < t["sy"] / 2 + 0.05), None)
            if table is None:
                continue
            total += 1
            off = pickup_yaw_offset(table, facing_yaw(table) + box["rot"])
            start = house.ROOMS[house.room_of(table["x"], table["y"])][0][:2]
            target = (box["x"], box["y"], house.CHOCOLATE_BOX_CENTER_Z)
            a = find_approach(target, table, house.obstacles(), start, POSITIONS, LIMITS, HumanoidSession.CLEAR_TIGHT,
                              robot_z=0.3057, yaw_offset_deg=off)
            if a is None:
                continue                               # the caller falls back to the square stance
            found += 1
            self.assertAlmostEqual(a.yaw_deg, facing_yaw(table) + off)
            f, ly = robot_frame(a.target[:2], a.base, a.yaw_deg)
            self.assertTrue(REACH_F[0] <= f <= REACH_F[1] and REACH_LY[0] <= ly <= REACH_LY[1])
        self.assertEqual(total, 24)
        print(f"turned pickup stance available for {found} of {total} home boxes")
        self.assertGreater(found, 0)


class ForearmNeighbourTest(unittest.TestCase):
    """Fix log #122: a turned stance must not bring a slot neighbour under the right forearm."""

    def test_live_case_9_dec_is_caught(self):
        from orbit_ros.nao.table_manipulation import pickup_forearm_neighbours
        blue, green = (9.86, 6.35), {"x": 9.86, "y": 6.26}       # table 2 slots 1 and 2, facing yaw 0
        self.assertTrue(pickup_forearm_neighbours(blue, [green], 0 + 32))   # turned: green under the forearm
        self.assertFalse(pickup_forearm_neighbours(blue, [green], 0))       # square: level with the box, tolerated

    def test_left_neighbour_and_far_neighbours_are_ignored(self):
        from orbit_ros.nao.table_manipulation import pickup_forearm_neighbours
        c = (0.0, 0.0)
        self.assertFalse(pickup_forearm_neighbours(c, [{"x": 0.0, "y": 0.09}], 32))    # left side
        self.assertFalse(pickup_forearm_neighbours(c, [{"x": 0.0, "y": -0.18}], 32))   # two slots away
        self.assertFalse(pickup_forearm_neighbours(c, [{"x": 0.09, "y": -0.05}], 32))  # in front

    def test_every_square_home_neighbour_at_one_slot_is_caught_when_turned(self):
        from orbit_ros.nao.table_manipulation import pickup_forearm_neighbours
        for f in (0, 90, 180, -90):
            for off in (15, 32, 45):
                y = math.radians(f)
                right = (math.sin(y), -math.cos(y))
                n = {"x": 0.09 * right[0], "y": 0.09 * right[1]}
                self.assertTrue(pickup_forearm_neighbours((0, 0), [n], f + off), (f, off))

    def test_live_placement_case_9_dec_is_caught(self):
        # Fix log #127, mcp_grasp_subset2 9 Dec 14:21 (logs/live/events.jsonl): return red to its home slot 0 of table 1
        # with the #111 placement stance turned +31.2 deg; RWristYaw touched blue at (1.157, 4.365), the centre of slot 1.
        from orbit_ros.nao.table_manipulation import pickup_forearm_neighbours, slot_centres
        table = next(it for it in house.ITEMS if it["label"] == "table 1")
        slots = slot_centres(table)
        self.assertLess(math.dist(slots[1], (1.1569, 4.3648)), 0.02)
        blue = {"x": slots[1][0], "y": slots[1][1], "sx": 0.025, "sy": 0.025}
        self.assertTrue(pickup_forearm_neighbours(slots[0], [blue], facing_yaw(table) + 31.2))
        self.assertFalse(pickup_forearm_neighbours(slots[0], [blue], facing_yaw(table)))
