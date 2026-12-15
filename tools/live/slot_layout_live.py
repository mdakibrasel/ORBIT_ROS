"""Live: the fixed chocolate-box layout (fix log #103) on all four tables, verified by the Supervisor and the camera.

SETUP: every box at its world-file home (the same reset the route and matrix runs use; recorded in the output).
1. Initial camera survey of all tables against the Supervisor.
2. Two rounds of ring transfers through the MCP dispatch (table 1->2, 2->3, 3->4, 4->1, twice): every table is a source
   and a destination twice. The NAO walks, grasps, carries and places each box itself; nothing is teleported.
   Before each transfer this script predicts the destination slot from the MEASURED layout with its own copy of the rule
   (first free slot without a box in the next slot, lowest index first). Verified after each transfer:
     - Supervisor: the box upright on the destination table, IN the predicted slot (centre within 20 mm of the slot
       centre), lying along the table (yaw within 20 degrees), hand connector unlocked, no other box moved > 5 mm;
     - camera: survey_boxes of the destination table reports the box's colour in that slot.
   A transfer that fails with the box still upright on its source table is tried once more (the run records both).
3. Full table: two more transfers fill table 3 to eight boxes, then a transfer to table 3 must be refused BEFORE
   anything is picked up (status rejected, reason destination_full), with no box moved.
4. Already in place: a same-table transfer to the slot the box already stands in must return ok without moving it.
5. Final: all 24 boxes measured (table, slot, yaw, upright, distinct slots) and a camera survey of every table.

    python tools/live/slot_layout_live.py [A-B ...]     # with routes (e.g. 1-2 1-2 2-3 2-3): only these transfers
Writes results_experiments/slot_layout_<stamp>/ summary.json, steps.jsonl, surveys.json
"""
import json, math, os, sys, time
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT); os.chdir(ROOT)
from orbit_ros import live_status
from orbit_ros.nao import house
from orbit_ros.nao.humanoid import HumanoidSession
from orbit_ros.nao.mcp_server import HumanoidMcpServer
from orbit_ros.nao.table_manipulation import free_table_spots, slot_centres, yaw_off_table_deg
from tools.live.box_routes_live import call, compare_survey

STAMP = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime())
OUT = os.path.join("results_experiments", f"slot_layout_{STAMP}")
TABLE = {n: next(it for it in house.ITEMS if it["label"] == f"table {n}") for n, *_ in house.TABLES}
IN_SLOT_M, YAW_MAX_DEG, OTHERS_MAX_M = 0.02, 20.0, 0.005


def measure(s):
    """Supervisor: {name: {colour, center, table, slot, slot_error_m, yaw_off_deg, upright}} for every box."""
    nodes = s.nao._named_root_nodes()
    out = {}
    for i, it in enumerate(house.ITEMS):
        if not it["label"].endswith(" chocolate box"): continue
        name = f"{it['label'].replace(' ', '_')}_{i}"
        node = nodes[name]
        c = s.nao._box_center(node)
        r = node.getOrientation()
        table = next((n for n, t in TABLE.items()
                      if abs(c[0] - t["x"]) <= t["sx"] / 2 and abs(c[1] - t["y"]) <= t["sy"] / 2), None)
        row = {"colour": it["label"].split()[0], "center": [round(v, 4) for v in c], "table": table, "slot": None,
               "slot_error_m": None, "yaw_off_deg": None, "upright": r[8] > 0.9 and abs(c[2] - house.CHOCOLATE_BOX_CENTER_Z) <= 0.025}
        if table is not None:
            d = [math.dist(p, c[:2]) for p in slot_centres(TABLE[table])]
            k = min(range(8), key=lambda j: d[j])
            row["slot_error_m"] = round(d[k], 4)
            row["slot"] = k if d[k] <= IN_SLOT_M else None
            row["yaw_off_deg"] = round(yaw_off_table_deg(math.degrees(math.atan2(r[3], r[0])), TABLE[table]), 1)
        out[name] = row
    return out


def expected_slot(m, table, moving=None, same_table=False):
    """This script's own copy of the slot rule, from the measured layout."""
    size = house.box_world_size(TABLE[table])
    occ = [{"x": v["center"][0], "y": v["center"][1], "sx": size[0], "sy": size[1]}
           for n, v in m.items() if v["table"] == table and (n != moving or same_table)]
    free = free_table_spots(TABLE[table], occ)
    taken = {v["slot"] for n, v in m.items() if v["table"] == table and v["slot"] is not None and (n != moving or same_table)}
    idx = [min(range(8), key=lambda j: math.dist(slot_centres(TABLE[table])[j], p)) for p in free]
    if not idx: return None
    clear = [k for k in idx if k + 1 not in taken]
    return min(clear) if clear else min(idx)


def pick_colour(m, a, b):
    """The box in the lowest slot of table a whose colour is unique on a and absent from b (unambiguous later picks)."""
    on_a = sorted(((v["slot"], n, v["colour"]) for n, v in m.items() if v["table"] == a and v["slot"] is not None))
    cols_a = [c for _, _, c in on_a]
    cols_b = {v["colour"] for v in m.values() if v["table"] == b}
    for _k, n, c in on_a:
        if cols_a.count(c) == 1 and c not in cols_b: return n, c
    for _k, n, c in on_a:
        if cols_a.count(c) == 1: return n, c
    return None, None


def parse_routes(args):
    """['1-2', '2-3'] -> [(1, 2), (2, 3)]; anything else is an error, before a controller is started."""
    routes = []
    for a in args:
        parts = a.split("-")
        if len(parts) != 2 or not all(p in ("1", "2", "3", "4") for p in parts) or parts[0] == parts[1]:
            raise SystemExit(f"invalid route {a!r}; use A-B with two different tables from 1 to 4")
        routes.append((int(parts[0]), int(parts[1])))
    return routes


def main(routes=()):
    os.makedirs(OUT, exist_ok=True)
    s = HumanoidSession(sim="webots", log_dir=False)
    srv = HumanoidMcpServer(s, "slot_layout_live")
    s.load_scene("living_room")
    from tools.live._box_setup import reset_boxes_to_home
    setup_reset = reset_boxes_to_home(s)
    print("SETUP reset", json.dumps(setup_reset), flush=True)
    ring = list(routes) or [(1, 2), (2, 3), (3, 4), (4, 1)] * 2 + [(4, 3), (1, 3)]
    exp = live_status.Experiment(f"slot_layout_{STAMP}", "fixed slot layout on all tables", planned=len(ring) + 2,
                                 out_dir=OUT, groups=("transfer", "check"))
    surveys = {}
    m0 = measure(s)
    sv = call(srv, "survey_boxes", {})
    surveys["initial"] = {"survey": sv, "comparison": compare_survey(sv, {k: v for k, v in m0.items()})}
    print("SURVEY initial", json.dumps({k: v for k, v in surveys["initial"]["comparison"].items() if k != "rows"}), flush=True)
    log = open(os.path.join(OUT, "steps.jsonl"), "w", encoding="utf-8")
    steps, falls = [], 0

    def record(row):
        steps.append(row); log.write(json.dumps(row, default=str) + "\n"); log.flush()
        print(json.dumps({k: row.get(k) for k in ("kind", "route", "colour", "status", "expected_slot", "after_slot",
                                                  "slot_error_m", "yaw_off_deg", "verified", "message")}, default=str)[:600], flush=True)

    for a, b in ring:
        m = measure(s)
        box, colour = pick_colour(m, a, b)
        if box is None:
            record({"kind": "transfer", "route": [a, b], "status": "skipped", "message": "no unambiguous box", "verified": False}); continue
        want = expected_slot(m, b, moving=box, same_table=(a == b))
        tries = []
        n_grasps = len(s.grasp_attempts)
        for attempt in range(2):
            t0 = time.time()
            r = call(srv, "transfer_chocolate_box", {"colour": colour, "from_table": a, "to_table": b, "experimental": True})
            held = 0
            while r.get("status") != "ok" and s._carry_state is not None and held < 2:   # the tool asks for the same call
                held += 1
                r = call(srv, "transfer_chocolate_box", {"colour": colour, "from_table": a, "to_table": b, "experimental": True})
            tries.append({"status": r.get("status"), "message": r.get("message"), "wall_s": round(time.time() - t0, 1)})
            mm = measure(s)
            if r.get("status") == "ok" or s._carry_state is not None: break
            if not (mm[box]["table"] == a and mm[box]["upright"]): break     # not a clean miss: no second try
        m2 = measure(s)
        after = m2[box]
        others = {n: round(math.dist(m[n]["center"], m2[n]["center"]), 4) for n in m if n != box
                  and math.dist(m[n]["center"], m2[n]["center"]) > OTHERS_MAX_M}
        try: locked = bool(s.nao.hand_connector().isLocked())
        except Exception: locked = None
        sup_ok = (r.get("status") == "ok" and after["table"] == b and after["slot"] == want and after["upright"]
                  and after["yaw_off_deg"] is not None and after["yaw_off_deg"] <= YAW_MAX_DEG and not locked and not others)
        cam = call(srv, "survey_boxes", {"table": b}) if after["table"] == b else None
        cam_slots = {x["slot"]: x.get("colour") for t in ((cam or {}).get("data") or {}).get("tables", []) for x in t["boxes"]}
        cam_ok = None if cam is None else cam_slots.get(after["slot"]) == colour
        pose = s._pose(); falls += bool(pose["fallen"])
        row = {"kind": "transfer", "route": [a, b], "colour": colour, "box": box, "status": r.get("status"),
               "message": r.get("message"), "tries": tries, "tool_slot": (r.get("data") or {}).get("slot"),
               "expected_slot": want, "after_slot": after["slot"], "after_table": after["table"],
               "slot_error_m": after["slot_error_m"], "yaw_off_deg": after["yaw_off_deg"], "upright": after["upright"],
               "tool_placement_error_m": (r.get("data") or {}).get("placement_error_m"), "hand_connector_locked": locked,
               "other_boxes_moved_m": others, "camera_slot_colours_dest": cam_slots, "camera_confirms": cam_ok,
               "supervisor_ok": sup_ok, "verified": bool(sup_ok and cam_ok), "robot_pose": pose, "before": m[box], "after": after,
               "grasps": s.grasp_attempts[n_grasps:]}
        record(row)
        exp.cycle(f"{colour} {a}->{b}", row["verified"], group="transfer",
                  detail={"slot": after["slot"], "expected": want, "camera": cam_ok})
        if pose["fallen"]:
            print("FALL: run ended", flush=True); break
        if s._carry_state is not None:
            print("HELD: box still in the hand; run ended", flush=True); break

    # 3. full destination refused before pickup
    m = measure(s)
    on3 = sum(1 for v in m.values() if v["table"] == 3)
    box, colour = pick_colour(m, 2, 3)
    if on3 >= 8 and box is not None:
        r = call(srv, "transfer_chocolate_box", {"colour": colour, "from_table": 2, "to_table": 3, "experimental": True})
        m2 = measure(s)
        moved = {n: round(math.dist(m[n]["center"], m2[n]["center"]), 4) for n in m if math.dist(m[n]["center"], m2[n]["center"]) > 0.001}
        ok = (r.get("status") == "rejected" and (r.get("data") or {}).get("reason") == "destination_full"
              and not moved and s._carry_state is None)
        record({"kind": "full_table", "route": [2, 3], "colour": colour, "status": r.get("status"), "message": r.get("message"),
                "boxes_on_table_3": on3, "boxes_moved_m": moved, "verified": ok})
    else:
        record({"kind": "full_table", "route": [2, 3], "status": "skipped", "boxes_on_table_3": on3,
                "message": "table 3 was not full (an earlier transfer failed)", "verified": False})
    exp.cycle("full table refused", steps[-1]["verified"], group="check")

    # 4. already in its slot: not moved
    m = measure(s)
    cand = sorted((v["slot"], n, v["colour"]) for n, v in m.items() if v["table"] == 1 and v["slot"] is not None)
    cols = [c for _, _, c in cand]
    pick = next(((k, n, c) for k, n, c in cand if cols.count(c) == 1), None)
    if pick:
        k, n, c = pick
        spot = list(slot_centres(TABLE[1])[k])
        r = s._t_transfer_chocolate_box(c, 1, 1, True, spot=spot)     # spot is not an MCP argument: session call
        m2 = measure(s)
        moved = {x: round(math.dist(m[x]["center"], m2[x]["center"]), 4) for x in m if math.dist(m[x]["center"], m2[x]["center"]) > 0.001}
        ok = r.get("status") == "ok" and (r.get("data") or {}).get("moved") is False and not moved
        record({"kind": "already_in_slot", "route": [1, 1], "colour": c, "slot": k, "status": r.get("status"),
                "message": r.get("message"), "boxes_moved_m": moved, "verified": ok})
    else:
        record({"kind": "already_in_slot", "status": "skipped", "message": "no unambiguous box on table 1", "verified": False})
    exp.cycle("already in slot", steps[-1]["verified"], group="check")
    log.close()

    # 5. final layout
    mf = measure(s)
    sv = call(srv, "survey_boxes", {})
    surveys["final"] = {"survey": sv, "comparison": compare_survey(sv, mf), "supervisor": mf}
    json.dump(surveys, open(os.path.join(OUT, "surveys.json"), "w", encoding="utf-8"), indent=1, default=str)
    json.dump(s.grasp_attempts, open(os.path.join(OUT, "grasp_attempts.json"), "w", encoding="utf-8"), indent=1, default=str)
    per_table = {n: sorted((v["slot"], v["colour"]) for v in mf.values() if v["table"] == n and v["slot"] is not None) for n in TABLE}
    bad = {n: v for n, v in mf.items() if v["table"] is None or v["slot"] is None or not v["upright"]
           or (v["yaw_off_deg"] or 0) > YAW_MAX_DEG}
    dup = [(n, k) for n in TABLE for k in range(8) if sum(1 for v in mf.values() if v["table"] == n and v["slot"] == k) > 1]
    transfers = [x for x in steps if x["kind"] == "transfer"]
    summary = {"started_utc": STAMP, "setup_boxes_reset_to_home": setup_reset,
               "transfers": len(transfers), "transfers_verified": sum(x["verified"] for x in transfers),
               "transfers_in_predicted_slot": sum(1 for x in transfers if x.get("after_slot") is not None and x.get("after_slot") == x.get("expected_slot")),
               "full_table_refused": next((x["verified"] for x in steps if x["kind"] == "full_table"), None),
               "already_in_slot_not_moved": next((x["verified"] for x in steps if x["kind"] == "already_in_slot"), None),
               "final_boxes_in_a_slot": 24 - len(bad), "final_boxes_not_in_a_slot": bad, "final_duplicate_slots": dup,
               "final_layout": per_table, "max_slot_error_m": max((v["slot_error_m"] or 0) for v in mf.values()),
               "max_yaw_off_deg": max((v["yaw_off_deg"] or 0) for v in mf.values()), "falls": falls,
               "camera_initial": {k: v for k, v in surveys["initial"]["comparison"].items() if k != "rows"},
               "camera_final": {k: v for k, v in surveys["final"]["comparison"].items() if k != "rows"}}
    json.dump(summary, open(os.path.join(OUT, "summary.json"), "w", encoding="utf-8"), indent=1, default=str)
    exp.finish(note=json.dumps({k: summary[k] for k in ("transfers_verified", "final_boxes_in_a_slot", "falls")}))
    print("SUMMARY", json.dumps(summary, default=str), "OUT", OUT, flush=True)


if __name__ == "__main__":
    chosen = parse_routes(sys.argv[1:])
    from orbit_mcp_server import _WebotsControllerLock
    lock = _WebotsControllerLock().acquire()
    try:
        main(chosen)
    finally:
        lock.release()
