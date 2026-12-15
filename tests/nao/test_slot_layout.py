"""Fixed chocolate-box layout (fix log #103): one row of eight slots per table, a deterministic slot choice shared by the
transfer tool and the route planner, a per-slot inventory, a full table refused before pickup, placements checked
against the slot, and the status overlay cleared at the start of every task."""
import math
import unittest

from orbit_ros.nao import box_routes, house
from orbit_ros.nao.humanoid import FakeNao, HumanoidSession
from orbit_ros.nao.table_manipulation import (SLOT_CLEARANCE_M, SLOT_TOLERANCE_M, SLOT_YAW_TOLERANCE_DEG, facing_yaw, free_table_spots,
                                              placement_risk, slot_centres, slot_choice_key, slot_index, table_slots,
                                              yaw_off_table_deg)

TABLES = {n: next(it for it in house.ITEMS if it["label"] == f"table {n}") for n in range(1, 5)}
SIZE = {n: house.box_world_size(t) for n, t in TABLES.items()}


def box_at(n, xy, name=None):
    return {"x": xy[0], "y": xy[1], "sx": SIZE[n][0], "sy": SIZE[n][1], **({"object": name} if name else {})}


def choose_slot(n, occupied):
    """The transfer tool's rule (humanoid._transfer_chocolate_box): free spots sorted by slot_choice_key."""
    taken = {k for k in (slot_index(TABLES[n], (o["x"], o["y"])) for o in occupied) if k is not None}
    free = free_table_spots(TABLES[n], occupied)
    if not free: return None
    return min((slot_index(TABLES[n], p) for p in free), key=lambda k: slot_choice_key(k, taken))


class TestLayoutGeometry(unittest.TestCase):
    def test_eight_evenly_spaced_slots_inside_every_table_with_edge_clearance(self):
        for n, t in TABLES.items():
            c = slot_centres(t)
            self.assertEqual(len(c), 8)
            gaps = [math.dist(a, b) for a, b in zip(c, c[1:])]
            for g in gaps: self.assertAlmostEqual(g, 0.09, places=6)
            for x, y in c:              # box fully on the table with at least 3 cm to the short ends and the long edges
                bx, by = SIZE[n]
                self.assertLessEqual(abs(x - t["x"]) + bx / 2, t["sx"] / 2 - 0.03 + 1e-9, (n, x, y))
                self.assertLessEqual(abs(y - t["y"]) + by / 2, t["sy"] / 2 - 0.03 + 1e-9, (n, x, y))

    def test_neighbouring_slots_leave_finger_clearance(self):
        gap = 0.09 - house.CHOCOLATE_BOX_SIZE[0]
        self.assertGreaterEqual(gap, SLOT_CLEARANCE_M)

    def test_slot_index_tolerance(self):
        t = TABLES[3]; c = slot_centres(t)
        (ax, ay), _ = house.table_axes(t)
        self.assertEqual(slot_index(t, c[4]), 4)
        self.assertEqual(slot_index(t, (c[4][0] + 0.0078 * ax, c[4][1] + 0.0078 * ay)), 4)    # largest live error
        self.assertIsNone(slot_index(t, (c[4][0] + 0.045 * ax, c[4][1] + 0.045 * ay)))        # between two slots
        self.assertIsNone(slot_index(t, (c[4][0] + (SLOT_TOLERANCE_M + 0.001) * ax, c[4][1])))

    def test_yaw_folded_to_box_symmetry(self):
        t = TABLES[1]
        self.assertAlmostEqual(yaw_off_table_deg(t["rot"], t), 0.0)
        self.assertAlmostEqual(yaw_off_table_deg(t["rot"] + 90, t), 0.0)
        self.assertAlmostEqual(yaw_off_table_deg(t["rot"] - 12, t), 12.0)
        self.assertAlmostEqual(yaw_off_table_deg(t["rot"] + 45, t), 45.0)

    def test_next_slot_is_on_the_robots_right_on_every_table(self):
        # slot_choice_key relies on this: a box in slot k+1 is under the right wrist when placing into slot k
        for n, t in TABLES.items():
            c = slot_centres(t)
            for k in range(7):
                self.assertTrue(placement_risk(c[k], [box_at(n, c[k + 1])], facing_yaw(t))[0], (n, k))
                self.assertFalse(placement_risk(c[k + 1], [box_at(n, c[k])], facing_yaw(t))[0], (n, k))


class TestSlotInventory(unittest.TestCase):
    def test_home_layout_inventory(self):
        for n, t in TABLES.items():
            occ = [box_at(n, (b["x"], b["y"]), b["colour"]) for b in house.CHOCOLATE_BOXES if b["table"] == n]
            slots, off = table_slots(t, occ)
            self.assertEqual(off, [])
            self.assertEqual([s["state"] for s in slots], ["occupied"] * 6 + ["free"] * 2)
            self.assertEqual([s["box"] for s in slots[:6]], list(house.CHOCOLATE_COLOURS))

    def test_off_slot_box_is_listed_and_blocks_its_neighbours(self):
        t = TABLES[2]; c = slot_centres(t)
        (ax, ay), _ = house.table_axes(t)
        pushed = box_at(2, (c[3][0] + 0.05 * ax, c[3][1] + 0.05 * ay), "orange")          # live 8 Dec, fix log #94
        slots, off = table_slots(t, [pushed])
        self.assertEqual([o["object"] for o in off], ["orange"])
        self.assertEqual(slots[3]["state"], "blocked"); self.assertEqual(slots[4]["state"], "blocked")
        self.assertEqual(slots[0]["state"], "free")

    def test_two_boxes_in_one_slot_second_is_off_slot(self):
        t = TABLES[1]; c = slot_centres(t)
        slots, off = table_slots(t, [box_at(1, c[2], "a"), box_at(1, (c[2][0] + 0.003, c[2][1]), "b")])
        self.assertEqual(slots[2]["box"], "a"); self.assertEqual([o["object"] for o in off], ["b"])

    def test_box_turned_past_the_placement_limit_is_off_slot(self):
        # live 9 Dec (route_rerun): blue released on table 3 7.7 mm from the slot centre but turned 26 deg; the place
        # check called it failed, so the inventory must not count it as standing correctly in its slot
        for n, t in TABLES.items():
            c = slot_centres(t)
            turned = {**box_at(n, c[4], "blue"), "yaw_deg": t["rot"] + 26.0}
            straight = {**box_at(n, c[1], "red"), "yaw_deg": t["rot"] + 90.0 + 3.0}       # 90-degree symmetric box
            slots, off = table_slots(t, [turned, straight])
            self.assertEqual([o["object"] for o in off], ["blue"], n)
            self.assertEqual(slots[1]["state"], "occupied")
            self.assertNotEqual(slots[4]["state"], "occupied")
            at_limit = {**box_at(n, c[4], "blue"), "yaw_deg": t["rot"] + SLOT_YAW_TOLERANCE_DEG}
            self.assertEqual(table_slots(t, [at_limit])[1], [], n)


class TestDeterministicChoice(unittest.TestCase):
    def test_fills_the_lowest_free_slot_first(self):
        for n in TABLES:
            occ = [box_at(n, (b["x"], b["y"])) for b in house.CHOCOLATE_BOXES if b["table"] == n]
            self.assertEqual(choose_slot(n, occ), 6)
            occ.append(box_at(n, slot_centres(TABLES[n])[6]))
            self.assertEqual(choose_slot(n, occ), 7)

    def test_gap_with_a_box_on_its_wrist_side_comes_after_a_clear_slot(self):
        n = 2; c = slot_centres(TABLES[n])
        occ = [box_at(n, c[k]) for k in (0, 2, 3, 4, 5)]          # slot 1 free but slot 2 (wrist side) taken
        self.assertEqual(choose_slot(n, occ), 6)

    def test_gap_without_wrist_neighbour_is_filled_first(self):
        n = 4; c = slot_centres(TABLES[n])
        occ = [box_at(n, c[k]) for k in (0, 1, 3, 4)]             # slot 2: slot 3 taken -> risky; slot 5 is clear
        self.assertEqual(choose_slot(n, occ), 5)
        occ = [box_at(n, c[k]) for k in (1, 2)]                   # slot 0 risky (slot 1 taken), slot 3 clear
        self.assertEqual(choose_slot(n, occ), 3)

    def test_occupied_slot_is_never_chosen_and_full_table_gives_none(self):
        for n in TABLES:
            c = slot_centres(TABLES[n]); occ = []
            for _ in range(8):
                k = choose_slot(n, occ)
                self.assertIsNotNone(k)
                self.assertNotIn(k, {slot_index(TABLES[n], (o["x"], o["y"])) for o in occ})
                occ.append(box_at(n, c[k]))
            self.assertIsNone(choose_slot(n, occ))
            self.assertEqual(free_table_spots(TABLES[n], occ), [])

    def test_same_choice_every_time(self):
        n = 3; c = slot_centres(TABLES[n])
        occ = [box_at(n, c[k]) for k in (0, 1, 2, 5)]
        self.assertEqual({choose_slot(n, list(occ)) for _ in range(20)}, {choose_slot(n, occ)})


class TestRepeatedTransfers(unittest.TestCase):
    """A model of the house inventory driven through many transfers with the tool's rule and the measured state after
    each one: the layout stays on slots, no slot is used twice, and every table's row stays packed."""

    def run_transfers(self, sequence):
        state = {n: {} for n in TABLES}
        for b in house.CHOCOLATE_BOXES:
            state[b["table"]][slot_index(TABLES[b["table"]], (b["x"], b["y"]))] = f"{b['colour']}{b['table']}"
        refused = 0
        for a, b in sequence:
            if not state[a]: continue
            k_src = min(state[a])                                  # deterministic source pick for the model
            name = state[a][k_src]
            occ = [box_at(b, slot_centres(TABLES[b])[k]) for k in state[b] if not (a == b and k == k_src)]
            if a == b: occ.append(box_at(b, slot_centres(TABLES[b])[k_src]))
            dest = choose_slot(b, occ)
            if dest is None:
                refused += 1                                       # the tool refuses before pickup: nothing moves
                continue
            del state[a][k_src]
            self.assertNotIn(dest, state[b])
            state[b][dest] = name
        return state, refused

    def test_one_hundred_transfers_keep_every_box_in_a_distinct_slot(self):
        seq = [((i * 7) % 4 + 1, (i * 3 + 1) % 4 + 1) for i in range(100)]
        state, _ = self.run_transfers(seq)
        names = [v for t in state.values() for v in t.values()]
        self.assertEqual(len(names), 24); self.assertEqual(len(set(names)), 24)
        for n, slots in state.items():
            self.assertTrue(set(slots) <= set(range(8)))

    def test_full_destination_is_refused_and_nothing_is_lost(self):
        seq = [(1, 2)] * 6                                         # table 2 holds 6, two more fit
        state, refused = self.run_transfers(seq)
        self.assertEqual(len(state[2]), 8); self.assertEqual(refused, 4); self.assertEqual(len(state[1]), 4)
        self.assertEqual(sorted(state[2]), list(range(8)))

    def test_planner_destination_matches_the_tool_rule(self):
        state = box_routes.home_state()
        plan = box_routes.plan(state, start_table=1)
        self.assertIsNotNone(plan)
        st = {t: dict(v) for t, v in state.items()}
        for step in plan:
            a, b, k = step["from"], step["to"], step["from_slot"]
            del st[a][k]
            taken = set(st[b]) | ({k} if a == b else set())
            occ = [box_at(b, slot_centres(TABLES[b])[s]) for s in taken]
            self.assertEqual(step["to_slot_planned"], choose_slot(b, occ), step)
            st[b][step["to_slot_planned"]] = step["colour"]


class TestOverlayTarget(unittest.TestCase):
    def test_a_new_task_does_not_show_the_previous_target(self):
        s = HumanoidSession(sim="fake", log_dir=False, memory=False, backend=FakeNao())
        s.load_scene("living_room")
        s._dbg["target"] = {"label": "table 2", "x": 9.0, "y": 6.0}        # left by the previous transfer
        seen = []
        s._show = lambda: seen.append(list(s.debug_view()["summary"]))     # what the overlay would draw now
        s.robot_call("turn", {"direction": "left", "degrees": 40})
        running = [l for l in seen if "-> running" in l[0]]
        self.assertTrue(running)
        self.assertEqual(running[0][1], "target: none")


class TestPickupWristGuard(unittest.TestCase):
    def test_live_box_routes5b_red_slot0_is_blocked_by_displaced_blue(self):
        from orbit_ros.nao.table_manipulation import pickup_wrist_neighbours
        t = TABLES[2]
        red = (9.86, 6.44)                                          # Supervisor, slot 0 of table 2
        blue = {"x": 9.8313, "y": 6.3949, "object": "blue box of table 2"}   # after the missed grasp
        b = pickup_wrist_neighbours(red, [blue], facing_yaw(t))
        self.assertEqual(len(b), 1); self.assertAlmostEqual(b[0]["distance_m"], 0.0535, places=3)

    def test_regular_neighbours_and_left_side_boxes_do_not_block(self):
        from orbit_ros.nao.table_manipulation import pickup_wrist_neighbours
        for n, t in TABLES.items():
            c = slot_centres(t)
            others = [{"x": c[k][0], "y": c[k][1]} for k in (2, 4)]
            self.assertEqual(pickup_wrist_neighbours(c[3], others, facing_yaw(t)), [], n)
            (ax, ay), _ = house.table_axes(t)
            left_close = {"x": c[3][0] - 0.05 * ax, "y": c[3][1] - 0.05 * ay}     # toward slot 2: robot's left
            self.assertEqual(pickup_wrist_neighbours(c[3], [left_close], facing_yaw(t)), [], n)
            right_close = {"x": c[3][0] + 0.05 * ax, "y": c[3][1] + 0.05 * ay}
            self.assertEqual(len(pickup_wrist_neighbours(c[3], [right_close], facing_yaw(t))), 1, n)


class TestGraspDiagnostics(unittest.TestCase):
    """The per-grasp snapshot (fix log #104) reports offsets in the robot frame and the hand frame from measured poses."""

    class Node:
        def __init__(self, p, R): self.p, self.R = p, R
        def getPosition(self): return self.p
        def getOrientation(self): return self.R
        def getContactPoints(self, *a): return []

    def test_snapshot_offsets_for_a_known_pose(self):
        from orbit_ros.nao.humanoid import WebotsNao
        I = [1, 0, 0, 0, 1, 0, 0, 0, 1]
        Rz90 = [0, -1, 0, 1, 0, 0, 0, 0, 1]                       # robot facing +y
        w = WebotsNao.__new__(WebotsNao); w.node = self.Node([1, 2, 0.3], Rz90)
        snap = WebotsNao._grasp_snapshot(w, self.Node([1.0, 2.25, 0.375], I), self.Node([1.02, 2.22, 0.39], I), {})
        self.assertEqual(snap["hand_robot"][:2], [0.22, -0.02])
        self.assertAlmostEqual(snap["forward_offset_m"], 0.03); self.assertAlmostEqual(snap["lateral_offset_m"], 0.02)
        self.assertEqual(snap["hand_rpy_robot_deg"], [0.0, 0.0, -90.0])

    def test_contact_sides(self):
        from orbit_ros.nao.humanoid import WebotsNao
        sides = WebotsNao._contact_sides(["RPhalanx2", "RPhalanx7", "RPhalanx5"])
        self.assertEqual(sides, {"finger_side": ["RPhalanx2", "RPhalanx5"], "thumb_side": ["RPhalanx7"]})


if __name__ == "__main__":
    unittest.main()
