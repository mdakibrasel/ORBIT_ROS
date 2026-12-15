"""Placement yaw compensation (fix log #111): the box is rigid in the locked hand, so the robot stands turned by the
opposite of the held box's yaw and the box is released along the table axis."""
import math
import unittest

from orbit_ros.nao import house
from orbit_ros.nao.humanoid import HumanoidSession
from orbit_ros.nao.reach_kinematics import ARM_JOINTS
from orbit_ros.nao.table_manipulation import (REACH_F, REACH_LY, STAND_GAP_MIN, SLOT_YAW_TOLERANCE_DEG, TORSO_HALF_WIDTH_M,
                                              _gap, facing_yaw, find_approach, fold_yaw_deg, free_table_spots,
                                              partial_yaw_offsets, placement_yaw_offset, robot_frame, slot_centres,
                                              turned_approach, yaw_off_table_deg)

TABLES = {n: next(it for it in house.ITEMS if it["label"] == f"table {n}") for n in range(1, 5)}
LIMITS = [(-2.08567, 2.08567), (-1.32645, 0.314159), (-2.08567, 2.08567), (0, 1.54462), (-1.82387, 1.82387)]
POSITIONS = {name: {"position_rad": v, "min_rad": lo, "max_rad": hi}
             for name, v, (lo, hi) in zip(ARM_JOINTS, (1.4, 0.0, 0.0, 0.5, 0.0), LIMITS)}


def released_yaw_off(table, box_yaw, robot_yaw_at_lift, robot_yaw_at_place):
    """Yaw of the released box from the table axis when the held box keeps its yaw relative to the robot."""
    return yaw_off_table_deg(box_yaw - robot_yaw_at_lift + robot_yaw_at_place, table)


class FoldTest(unittest.TestCase):
    def test_fold_range_and_symmetry(self):
        for a in range(-400, 401, 7):
            f = fold_yaw_deg(a)
            self.assertGreater(f, -45.0 - 1e-9)
            self.assertLessEqual(f, 45.0)
            self.assertAlmostEqual(fold_yaw_deg(a + 90), f)
        self.assertAlmostEqual(fold_yaw_deg(46), -44)
        self.assertAlmostEqual(fold_yaw_deg(-130.5), -40.5)


# slot_layout_20261209T021109Z, all eight transfers: (destination table, box yaw after the lift, robot yaw at the lift
# (from the hand/box poses in both frames), robot yaw after the placement, measured yaw off the table axis at release).
LIVE_9_DEC = ((2, -6.4, 91.3, 7.4, 4.9), (3, -95.0, -1.3, 262.4, 19.9), (4, -22.8, -98.6, 92.8, 18.1),
              (1, -130.5, 82.9, 90.0, 36.6), (2, -5.9, 80.5, 9.4, 6.6), (3, -100.6, 8.3, 272.9, 22.2),
              (4, 64.1, -97.0, 98.6, 14.8), (1, -118.2, 88.6, 84.7, 41.3))


class PlacementYawOffsetTest(unittest.TestCase):
    def test_rigid_hold_model_matches_the_live_placements(self):
        # The yaw the box keeps in the hand predicts the release yaw within 10 deg in every transfer (the rest is the
        # release itself; measured 3-9 deg). It is the main part in the two large failures (33.4 of 36.6, 32.1 of 41.3).
        for table_no, box_yaw, robot_lift, robot_place, measured in LIVE_9_DEC:
            predicted = released_yaw_off(TABLES[table_no], box_yaw, robot_lift, robot_place)
            self.assertLessEqual(abs(predicted - measured), 10.0, (table_no, box_yaw))

    def test_compensated_stance_removes_the_held_yaw(self):
        for table_no, box_yaw, robot_lift, _place, _measured in LIVE_9_DEC:
            table = TABLES[table_no]
            square = facing_yaw(table)
            offset = placement_yaw_offset(table, box_yaw, robot_lift)
            self.assertLessEqual(abs(offset), 45.0)
            self.assertLess(released_yaw_off(table, box_yaw, robot_lift, square + offset), 5.0)
            # the heading tolerance of the settle (11 deg) alone keeps it inside the 20 deg limit; the release error
            # of 3-9 deg comes on top and is checked live, not here
            for err in (-11.0, 11.0):
                self.assertLess(released_yaw_off(table, box_yaw, robot_lift, square + offset + err),
                                SLOT_YAW_TOLERANCE_DEG)

    def test_straight_held_box_keeps_the_square_stance(self):
        for n, table in TABLES.items():
            f = facing_yaw(table)
            for box_yaw in (f, f + 90, f - 180, f + 4.9, f - 4.9):
                self.assertEqual(placement_yaw_offset(table, box_yaw, f), 0.0, (n, box_yaw))

    def test_offset_reaches_every_fold(self):
        table = TABLES[2]
        f = facing_yaw(table)
        for rel in range(-45, 46, 3):
            off = placement_yaw_offset(table, f + rel, f)
            self.assertLess(released_yaw_off(table, f + rel, f, f + off), YAW_EPS + 5.0)


YAW_EPS = 1e-6


class TurnedStanceTest(unittest.TestCase):
    def approach(self, target, table, start, offset):
        return find_approach(target, table, house.obstacles(), start, POSITIONS, LIMITS, HumanoidSession.CLEAR_TIGHT,
                             robot_z=0.3057, yaw_offset_deg=offset)

    def test_zero_offset_is_the_old_square_stance(self):
        table = TABLES[1]
        spot = free_table_spots(table, [])[0]
        target = (*spot, house.CHOCOLATE_BOX_CENTER_Z)
        start = house.ROOMS[house.room_of(table["x"], table["y"])][0][:2]
        a = self.approach(target, table, start, 0.0)
        self.assertIsNotNone(a)
        self.assertAlmostEqual(a.yaw_deg, facing_yaw(table))

    def test_turned_stances_keep_the_target_in_reach_and_the_torso_off_the_edge(self):
        found = 0
        for n, table in TABLES.items():
            start = house.ROOMS[house.room_of(table["x"], table["y"])][0][:2]
            for spot in free_table_spots(table, []):
                target = (*spot, house.CHOCOLATE_BOX_CENTER_Z)
                for offset in (-40.0, -25.0, 25.0, 40.0):
                    a = self.approach(target, table, start, offset)
                    if a is None:
                        continue                  # refused: the caller falls back to the square stance
                    found += 1
                    self.assertAlmostEqual(a.yaw_deg, facing_yaw(table) + offset)
                    f, ly = robot_frame(a.target[:2], a.base, a.yaw_deg)
                    self.assertTrue(REACH_F[0] <= f <= REACH_F[1] and REACH_LY[0] <= ly <= REACH_LY[1], (n, spot, offset))
                    self.assertGreaterEqual(_gap(*a.base, table) + 1e-6,
                                            STAND_GAP_MIN + TORSO_HALF_WIDTH_M * math.sin(math.radians(abs(offset))))
        self.assertGreater(found, 0)              # compensation is available for at least some slots

    def test_offset_outside_45_degrees_is_rejected(self):
        table = TABLES[1]
        spot = free_table_spots(table, [])[0]
        with self.assertRaises(ValueError):
            self.approach((*spot, house.CHOCOLATE_BOX_CENTER_Z), table, (0.0, 0.0), 50.0)


class PartialTurnTest(unittest.TestCase):
    """Fix log #137: the largest safe part of the turn is used when the full turn has no safe stance."""

    def approach_to(self, table, spot, start):
        return lambda offset: find_approach((*spot, house.CHOCOLATE_BOX_CENTER_Z), table, house.obstacles(), start,
                                            POSITIONS, LIMITS, HumanoidSession.CLEAR_TIGHT, robot_z=0.3057,
                                            yaw_offset_deg=offset)

    def test_offsets_shrink_toward_zero_and_keep_the_sign(self):
        for full in (31.0, -31.0, 45.0, 5.0):
            parts = partial_yaw_offsets(full)
            self.assertTrue(all(0 < abs(p) < abs(full) and p * full > 0 for p in parts), parts)
            self.assertEqual(parts, sorted(parts, key=abs, reverse=True))
        self.assertEqual(partial_yaw_offsets(0.0), [])

    def test_live_case_14_dec_green_to_slot_7_of_table_2(self):
        # slot_layout4: offset 31.0, no safe full turn, square stance used, released 26.4 deg off (limit 20)
        table, start = TABLES[2], (1.08, 3.9)
        spot = slot_centres(table)[7]
        approach_to = self.approach_to(table, spot, start)
        self.assertIsNone(approach_to(31.0))
        approach, used = turned_approach(approach_to, 31.0, lambda offset: False)
        self.assertAlmostEqual(approach.yaw_deg, facing_yaw(table) + used)
        self.assertGreaterEqual(used, 20.0)
        self.assertLess(31.0 - used + 9.0, SLOT_YAW_TOLERANCE_DEG + 1.0)    # remaining turn plus the largest release error

    def test_live_case_14_dec_orange_to_slot_7_of_table_3(self):
        # slot_layout4: offset 14.5 has no safe stance there, square stance used, released 24.3 deg off
        table, start = TABLES[3], (9.42, 6.1)
        approach_to = self.approach_to(table, slot_centres(table)[7], start)
        self.assertIsNone(approach_to(14.5))
        approach, used = turned_approach(approach_to, 14.5, lambda offset: False)
        self.assertIsNotNone(approach)
        self.assertIsNone(approach_to(used + 1.0))         # the largest safe turn in 1-degree steps
        self.assertGreaterEqual(used, 7.0)

    def test_full_turn_is_kept_when_it_is_safe(self):
        table = TABLES[2]
        start = house.ROOMS[house.room_of(table["x"], table["y"])][0][:2]
        _, used = turned_approach(self.approach_to(table, slot_centres(table)[2], start), 31.0, lambda offset: False)
        self.assertEqual(used, 31.0)

    def test_blocked_or_unreachable_partial_turns_are_never_used(self):
        seen = []
        approach, used = turned_approach(lambda o: seen.append(o), 31.0, lambda offset: offset > 10.0)
        self.assertIsNone(approach)
        self.assertEqual(used, 0.0)
        self.assertTrue(all(o <= 10.0 for o in seen), seen)


if __name__ == "__main__":
    unittest.main()
