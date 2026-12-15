"""Planning of the all-routes box transfer sequence (orbit_ros/nao/box_routes.py): pure planning, no simulator."""
import unittest

from orbit_ros.nao import box_routes, house


def replay(state, seq):
    """Apply the plan step by step, checking every rule the transfer tool enforces."""
    st = {t: dict(v) for t, v in state.items()}
    at = None
    for step in seq:
        a, b, c, k = step["from"], step["to"], step["colour"], step["from_slot"]
        if at is not None: assert a == at, f"not chained: robot at {at}, step starts at {a}"
        assert st[a].get(k) == c, "the planned box is not there"
        assert list(st[a].values()).count(c) == 1, "ambiguous source"
        del st[a][k]
        dest = step["to_slot_planned"]
        assert dest in box_routes.usable_slots(b) and dest not in st[b], "destination slot not free"
        assert not (a == b and dest == k), "same-table move back into its own slot"
        st[b][dest] = c
        at = b
    return st


class BoxRoutesTest(unittest.TestCase):
    def test_home_layout_has_six_colours_on_each_table(self):
        st = box_routes.home_state()
        self.assertEqual(sorted(st), [1, 2, 3, 4])
        for t, slots in st.items():
            self.assertEqual(sorted(slots.values()), sorted(house.CHOCOLATE_COLOURS), t)

    def test_plan_covers_all_sixteen_routes_chained_with_every_colour(self):
        st = box_routes.home_state()
        for start in (1, 2, 3, 4):
            seq = box_routes.plan(st, start)
            self.assertIsNotNone(seq, start)
            self.assertEqual(sorted((s["from"], s["to"]) for s in seq), [(a, b) for a in range(1, 5) for b in range(1, 5)])
            self.assertEqual(seq[0]["from"], start)
            self.assertEqual({s["colour"] for s in seq}, set(house.CHOCOLATE_COLOURS))
            final = replay(st, seq)
            self.assertEqual(sum(len(v) for v in final.values()), 24)       # no box lost or duplicated

    def test_replanning_the_remaining_routes_from_a_changed_layout(self):
        st = box_routes.home_state()
        st[3][6] = st[1].pop(0)                                             # red moved 1 -> 3 (now two reds on 3)
        rest = [(a, b) for a in range(1, 5) for b in range(1, 5) if (a, b) != (1, 3)]
        seq = box_routes.plan(st, 3, rest)
        self.assertIsNotNone(seq)
        self.assertTrue(all(not (s["from"] == 3 and s["colour"] == "red") for s in seq))   # never the ambiguous red
        replay(st, seq)

    def test_replanning_prefers_colours_not_moved_yet(self):
        # a run re-plans after every transfer; the colours moved so far must count, or one colour is chosen every time
        st = box_routes.home_state()
        seq = box_routes.plan(st, 4, [(4, 4)], used_colours={"blue", "green", "orange", "purple"})
        self.assertIn(seq[0]["colour"], {"red", "yellow"})
        self.assertEqual(box_routes.plan(st, 4, [(4, 4)])[0]["colour"], "blue")   # nothing used yet: first in order

    def test_a_dead_layout_is_answered_at_once_and_a_single_step_is_offered(self):
        # live 8 Dec (box_routes3, fix log #98): the search for a chain that cannot exist ran for minutes
        import time
        st = box_routes.home_state()
        c = st[2].pop(1); st[1][7] = c; c = st[1].pop(2); st[1][6] = c; c = st[1].pop(3); st[2][1] = c
        st[2].pop(0); st[2].pop(2)                                       # red knocked off, green pushed off its slot
        done = {(2, 1), (1, 1), (1, 2), (2, 2), (2, 3)}
        rem = [(a, b) for a in range(1, 5) for b in range(1, 5) if (a, b) not in done]
        t0 = time.time()
        self.assertIsNone(box_routes.plan(st, 2, rem, {"blue", "green", "orange"}))
        step = box_routes.next_step(st, 2, rem, {"blue", "green", "orange"})
        self.assertLess(time.time() - t0, 10)
        self.assertEqual((step["from"], step["to"]), (2, 4))              # the one route still leaving table 2
        replay(st, [step])

    def test_euler_condition(self):
        self.assertTrue(box_routes.euler_trail_possible([(1, 2), (2, 1), (1, 1)], 1))
        self.assertFalse(box_routes.euler_trail_possible([(1, 2), (1, 3)], 1))
        self.assertTrue(box_routes.euler_trail_possible([(2, 4)], 2))
        self.assertFalse(box_routes.euler_trail_possible([(2, 4)], 1))

    def test_no_plan_when_a_route_is_impossible(self):
        st = {t: {k: c for k, c in zip(box_routes.usable_slots(t), list(house.CHOCOLATE_COLOURS) * 2)} for t in (1, 2, 3, 4)}
        self.assertIsNone(box_routes.plan(st, 1, [(1, 2)]))                 # table 2 full: nowhere to put a box

    def test_slot_of_matches_the_built_boxes(self):
        for b in house.CHOCOLATE_BOXES:
            self.assertIsNotNone(box_routes.slot_of(b["table"], b["x"], b["y"]))
        self.assertIsNone(box_routes.slot_of(1, 0.0, 0.0))


if __name__ == "__main__":
    unittest.main()
