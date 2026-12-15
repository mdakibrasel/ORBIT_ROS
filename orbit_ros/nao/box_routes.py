"""Plan a chained sequence of chocolate-box transfers that covers every route between the tables.

Routes: every ordered pair of the four tables, including the same table (a box moved to another free slot of its own
table): 16 in all. The sequence is chained (each transfer starts at the table where the previous one ended, so the robot
never walks empty-handed between transfers) and every step must be executable by transfer_chocolate_box:
  - the source table holds exactly one box of the chosen colour (the tool refuses an ambiguous source);
  - the destination has a free usable slot (one of the eight slot positions is taken by the table's badge); for the
    same table, a free slot other than the box's own.
Colours are chosen so that all six are used and each box is moved at most once where possible. Pure planning from a
given table state; nothing here touches the simulator.
"""
from . import house
from .table_manipulation import slot_choice_key


def usable_slots(table_number):
    """Slot indices (into house.TABLE_BOX_SLOTS) where a box can stand on this table (the badge slot is excluded)."""
    from .table_manipulation import free_table_spots
    item = next(it for it in house.ITEMS if it["label"] == f"table {table_number}")
    free = free_table_spots(item, [])
    out = []
    for k, offset in enumerate(house.TABLE_BOX_SLOTS):
        x, y = house.table_slot_xy(item, offset)
        if any(abs(x - fx) < 1e-6 and abs(y - fy) < 1e-6 for fx, fy in free): out.append(k)
    return out


def slot_of(table_number, x, y, tolerance=0.03):
    """Index of the slot of that table nearest to (x, y), or None when the point is not within `tolerance` of a slot."""
    item = next(it for it in house.ITEMS if it["label"] == f"table {table_number}")
    best = None
    for k, offset in enumerate(house.TABLE_BOX_SLOTS):
        sx, sy = house.table_slot_xy(item, offset)
        d = ((sx - x) ** 2 + (sy - y) ** 2) ** 0.5
        if best is None or d < best[1]: best = (k, d)
    return best[0] if best and best[1] <= tolerance else None


def home_state():
    """{table: {slot: colour}} of the house as built (house.CHOCOLATE_BOXES)."""
    state = {n: {} for n, *_ in house.TABLES}
    for b in house.CHOCOLATE_BOXES:
        state[b["table"]][slot_of(b["table"], b["x"], b["y"])] = b["colour"]
    return state


def euler_trail_possible(routes, start):
    """A chained sequence using every route once starting at `start` is an Euler trail of the route multigraph (self-loops
    allowed): every table has out = in, except `start` may have out = in + 1 with one table at in = out + 1, and every
    route is reachable from `start`. Live 8 Dec (box_routes3, fix log #98): after two routes were dropped, the depth-first
    search proved "no chain" by trying every order and colour and kept the runner busy for minutes."""
    if not routes: return True
    out, inn, adj = {}, {}, {}
    for a, b in routes:
        out[a] = out.get(a, 0) + 1; inn[b] = inn.get(b, 0) + 1; adj.setdefault(a, set()).add(b)
    nodes = set(out) | set(inn)
    diff = {n: out.get(n, 0) - inn.get(n, 0) for n in nodes}
    if any(abs(d) > 1 for d in diff.values()): return False
    plus = [n for n, d in diff.items() if d == 1]
    if plus and plus != [start]: return False
    if not plus and out.get(start, 0) == 0: return False
    seen, todo = {start}, [start]
    while todo:
        for m in adj.get(todo.pop(), ()):
            if m not in seen: seen.add(m); todo.append(m)
    return all(a in seen for a, _ in routes)


def next_step(state, at, routes, used_colours=()):
    """One executable step when no chained plan exists: a route starting at `at` if possible, else any route; the first
    colour the transfer tool would accept, preferring colours not yet used. None when no route can be executed."""
    for r in sorted(routes, key=lambda r: (r[0] != at, r)):
        seq = plan(state, r[0], [r], used_colours)
        if seq: return seq[0]
    return None


def plan(state, start_table, routes=None, used_colours=(), max_nodes=20000):
    """-> list of steps {"from": a, "to": b, "colour": c, "from_slot": k} covering every route once, chained from
    start_table, or None when no such sequence exists. `state` is {table: {slot: colour}} (not modified).
    `used_colours`: colours already moved earlier in the run. A run re-plans after every transfer; without this each new
    plan started with nothing used and picked the same colour again (live 8 Dec, box_routes: green 8 times, red and
    yellow never verified)."""
    tables = sorted(state)
    routes = routes or [(a, b) for a in tables for b in tables]
    if not euler_trail_possible(routes, start_table):
        return None                                             # no chain can cover these routes from start_table
    usable = {t: usable_slots(t) for t in tables}
    moved_boxes = set()                                         # (table, slot) of boxes already moved once
    budget = [max_nodes]

    def options(st, a, b, used_colours):
        out = []
        counts = {}
        for c in st[a].values(): counts[c] = counts.get(c, 0) + 1
        free_b = [k for k in usable[b] if k not in st[b]]
        for k, c in st[a].items():
            if counts[c] != 1: continue                         # ambiguous source: refused by the tool
            if not free_b: continue                             # same table: its own slot is occupied, so not in free_b
            fresh = (a, k) not in moved_boxes
            out.append((c in used_colours, not fresh, c, k))    # unused colours first, then boxes not yet moved
        return sorted(out)

    def dfs(st, at, left, steps, used):
        if not left: return steps
        budget[0] -= 1
        if budget[0] < 0: return None                           # bounded: a dead layout must not hang the run
        for r in [r for r in left if r[0] == at]:
            a, b = r
            for _u, _m, c, k in options(st, a, b, used):
                st2 = {t: dict(v) for t, v in st.items()}
                del st2[a][k]
                # the same slot the transfer tool will choose (table_manipulation.slot_choice_key); on its own table
                # the box's old slot still counts as taken while it is moved
                taken = set(st2[b]) | ({k} if a == b else set())
                dest = min((s for s in usable[b] if s not in taken), key=lambda s: slot_choice_key(s, taken))
                st2[b][dest] = c
                moved_boxes.add((b, dest))
                found = dfs(st2, b, [x for x in left if x != r],
                            steps + [{"from": a, "to": b, "colour": c, "from_slot": k, "to_slot_planned": dest}],
                            used | {c})
                if found: return found
                moved_boxes.discard((b, dest))
        return None

    return dfs({t: dict(v) for t, v in state.items()}, start_table, list(routes), [], frozenset(used_colours))
