"""Live: all six box colours over every route between the four tables, same-table moves included (16 routes).

1. Camera survey of all tables (MCP survey_boxes) compared with the Supervisor-measured box positions: per slot,
   was the colour identified correctly, missed, or wrong.
2. Plan a chained sequence over the routes still to do (orbit_ros/nao/box_routes.py) from the MEASURED layout; after
   every transfer the layout is measured again and the rest is re-planned (the tool chooses the destination slot).
3. Each transfer goes through the MCP dispatch (transfer_chocolate_box): the NAO walks, grasps, carries and places the
   box itself (nothing is teleported). Verified afterwards by the Supervisor: the box is on the destination table, at a
   slot, upright, not held, and no other box moved more than 5 mm; then by the camera: survey_boxes of the destination
   table must report the box's colour in the slot where the Supervisor measured it.
4. A failed transfer whose box is still held is retried once (the tool asks for that); a route that fails twice is
   recorded as failed and left out. A fall ends the run.
5. Final camera survey of all tables, compared with the Supervisor again.

    python tools/live/box_routes_live.py [max_transfers]
Writes results_experiments/box_routes_<stamp>/ summary.json, steps.jsonl, surveys.json
"""
import json, math, os, sys, time
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT); os.chdir(ROOT)
from orbit_ros import live_status
from orbit_ros.nao import house, box_routes
from orbit_ros.nao.humanoid import HumanoidSession
from orbit_ros.nao.mcp_server import HumanoidMcpServer

STAMP = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime())
OUT = os.path.join("results_experiments", f"box_routes_{STAMP}")


def call(srv, name, args):
    r = srv.call_tool(name, args)
    p = r[0] if isinstance(r, tuple) else r
    return p if isinstance(p, dict) else {"status": "error", "message": str(p)}


def measure(s):
    """Supervisor: {name: {colour, center, table, slot, upright}} for every chocolate box."""
    nodes = s.nao._named_root_nodes()
    out = {}
    recs = [{"name": f"{it['label'].replace(' ', '_')}_{i}", "colour": it["label"].split()[0]}
            for i, it in enumerate(house.ITEMS) if it["label"].endswith(" chocolate box")]
    for r in recs:                          # every box, tipped or held ones too (chocolate_box_records refuses a tipped box)
        c = s.nao._box_center(nodes[r["name"]])
        table = None
        for n, _room, *_ in house.TABLES:
            item = next(it for it in house.ITEMS if it["label"] == f"table {n}")
            if abs(c[0] - item["x"]) <= item["sx"] / 2 and abs(c[1] - item["y"]) <= item["sy"] / 2: table = n
        out[r["name"]] = {"colour": r["colour"], "center": [round(v, 4) for v in c], "table": table,
                          "slot": None if table is None else box_routes.slot_of(table, c[0], c[1]),
                          "upright": abs(c[2] - house.CHOCOLATE_BOX_CENTER_Z) <= 0.025}
    return out


def layout(m):
    st = {n: {} for n, *_ in house.TABLES}
    for b in m.values():
        if b["table"] is not None and b["slot"] is not None and b["upright"]: st[b["table"]][b["slot"]] = b["colour"]
    return st


def compare_survey(survey, m):
    """Per slot: camera colour vs Supervisor colour."""
    truth = layout(m)
    rows = []
    for t in (survey.get("data") or {}).get("tables", []):
        cam = {b["slot"]: b.get("colour") for b in t["boxes"]}
        for slot in sorted(set(cam) | set(truth[t["table"]])):
            want, got = truth[t["table"]].get(slot), cam.get(slot)
            rows.append({"table": t["table"], "slot": slot, "supervisor": want, "camera": got,
                         "result": "correct" if want == got else ("missed" if got is None else
                                                                  ("extra" if want is None else "wrong colour"))})
    n = lambda k: sum(r["result"] == k for r in rows)
    return {"rows": rows, "correct": n("correct"), "missed": n("missed"), "wrong": n("wrong colour"), "extra": n("extra"),
            "boxes_on_tables": sum(len(v) for v in truth.values()),
            "tables_surveyed": [t["table"] for t in (survey.get("data") or {}).get("tables", [])]}


def nearest_table(s):
    p = s._pose()
    return min(house.TABLES, key=lambda t: math.hypot(t[2] - p["x"], t[3] - p["y"]))[0]


def main():
    max_transfers = int(sys.argv[1]) if len(sys.argv) > 1 else 40
    os.makedirs(OUT, exist_ok=True)
    s = HumanoidSession(sim="webots", log_dir=False)
    srv = HumanoidMcpServer(s, "box_routes_live")
    s.load_scene("living_room")
    from tools.live._box_setup import reset_boxes_to_home
    setup_reset = reset_boxes_to_home(s)                    # SETUP, before anything is measured: every box at its home
    print("SETUP reset", json.dumps(setup_reset), flush=True)
    tables = [n for n, *_ in house.TABLES]
    remaining = [(a, b) for a in tables for b in tables]
    exp = live_status.Experiment(f"box_routes_{STAMP}", "all colours over all table routes", planned=len(remaining),
                                 out_dir=OUT, groups=("same table", "other table"))
    surveys = {}
    m0 = measure(s)
    sv = call(srv, "survey_boxes", {})
    surveys["initial"] = {"survey": sv, "comparison": compare_survey(sv, m0)}
    print("SURVEY initial", json.dumps({k: v for k, v in surveys["initial"]["comparison"].items() if k != "rows"}), flush=True)
    steps, failed_routes, attempts, falls = [], [], {}, 0
    log = open(os.path.join(OUT, "steps.jsonl"), "w", encoding="utf-8")
    transfers = 0
    while remaining and transfers < max_transfers:
        m = measure(s)
        at = nearest_table(s)
        moved = {x["colour"] for x in steps if x["status"] == "ok"}   # every colour gets a turn (not one colour 8 times)
        seq = box_routes.plan(layout(m), at, remaining, moved)
        if seq is None:                                       # not chainable from here: start at another table
            seq = next((p for t in tables if t != at for p in [box_routes.plan(layout(m), t, remaining, moved)] if p), None)
        step = seq[0] if seq else box_routes.next_step(layout(m), at, remaining, moved)   # not chainable: one step
        if step is None:
            print("NO PLAN for", remaining, flush=True); break
        a, b, colour = step["from"], step["to"], step["colour"]
        box = next(n for n, v in m.items() if v["table"] == a and v["slot"] == step["from_slot"] and v["colour"] == colour)
        stop_held = False
        t0 = time.time()
        r = call(srv, "transfer_chocolate_box", {"colour": colour, "from_table": a, "to_table": b, "experimental": True})
        transfers += 1
        held_attempts = []
        while r.get("status") != "ok" and s._carry_state is not None and len(held_attempts) < 2:
            # stopped while holding the box (a sonar veto, settling, a contact): the tool asks for the same transfer again
            held_attempts.append({"status": r.get("status"), "message": r.get("message")})
            r = call(srv, "transfer_chocolate_box", {"colour": colour, "from_table": a, "to_table": b, "experimental": True})
            transfers += 1
        if held_attempts:
            r = {**r, "first_attempt": held_attempts[0], "held_attempts": held_attempts}
        if r.get("status") != "ok" and s._carry_state is not None:     # still held after 3 tries: put it back home
            it = house.ITEMS[int(box.rsplit("_", 1)[1])]          # the box's world-file item: its original table
            home = next(cb["table"] for cb in house.CHOCOLATE_BOXES
                        if cb["colour"] == colour and abs(cb["x"] - it["x"]) < 1e-6 and abs(cb["y"] - it["y"]) < 1e-6)
            back = call(srv, "return_chocolate_box", {"colour": colour, "home_table": home, "experimental": True})
            r = {**r, "returned_home": {"status": back.get("status"), "message": back.get("message")}}
            if s._carry_state is not None:
                print("HELD: box still in the hand after 3 transfer tries and a return; run ended", flush=True)
                stop_held = True
        m2 = measure(s)
        after = m2[box]
        others = {n: round(math.dist(m[n]["center"], m2[n]["center"]), 4) for n in m if n != box
                  and math.dist(m[n]["center"], m2[n]["center"]) > 0.005}
        try: locked = bool(s.nao.hand_connector().isLocked())
        except Exception: locked = None
        placed_ok = (r.get("status") == "ok" and after["table"] == b and after["slot"] is not None and after["upright"]
                     and not locked and not others and (a != b or after["slot"] != step["from_slot"]))
        cam = call(srv, "survey_boxes", {"table": b}) if placed_ok else None
        cam_slots = {x["slot"]: x.get("colour") for t in ((cam or {}).get("data") or {}).get("tables", []) for x in t["boxes"]}
        camera_ok = None if cam is None else cam_slots.get(after["slot"]) == colour
        pose = s._pose(); falls += bool(pose["fallen"])
        try: off_table = s._off_table_boxes()               # every box not standing upright on a table (fix log #102)
        except ValueError as exc: off_table = [{"error": str(exc)}]
        dropped = [o for o in off_table if o.get("where") != "held in the robot's hand"]
        row = {"route": [a, b], "colour": colour, "box": box, "from_slot": step["from_slot"], "status": r.get("status"),
               "message": r.get("message"), "first_attempt": r.get("first_attempt"),
               "placement_error_m": (r.get("data") or {}).get("placement_error_m"),
               "before": m[box], "after": after, "hand_connector_locked": locked, "other_boxes_moved_m": others,
               "camera_slot_colours_dest": cam_slots, "camera_confirms": camera_ok,
               "verified": bool(placed_ok and camera_ok), "robot_pose": pose, "boxes_off_table": off_table,
               "wall_s": round(time.time() - t0, 1)}
        steps.append(row); log.write(json.dumps(row, default=str) + "\n"); log.flush()
        exp.cycle(f"{colour} {a}->{b}", row["verified"], group="same table" if a == b else "other table",
                  detail={"status": row["status"], "slot": after["slot"], "camera": camera_ok, "error_m": row["placement_error_m"]})
        print(json.dumps({k: row[k] for k in ("route", "colour", "status", "placement_error_m", "verified", "camera_confirms",
                                              "wall_s")} | {"after_slot": after["slot"], "after_table": after["table"],
                                                            "message": str(row["message"])[:160]}), flush=True)
        if pose["fallen"]:
            print("FALL: run ended", flush=True); break
        if dropped:                                           # a box off its table: stop and keep the evidence as it is
            print("DROPPED: " + json.dumps(dropped, default=str) + "; run ended", flush=True); break
        if stop_held: break
        if row["status"] == "ok" and after["table"] == b:
            remaining.remove((a, b))                          # the route was driven (verification recorded either way)
        else:
            attempts[(a, b)] = attempts.get((a, b), 0) + 1
            if attempts[(a, b)] >= 2:
                remaining.remove((a, b)); failed_routes.append([a, b])
    log.close()
    mf = measure(s)
    sv = call(srv, "survey_boxes", {})
    surveys["final"] = {"survey": sv, "comparison": compare_survey(sv, mf), "supervisor": mf}
    print("SURVEY final", json.dumps({k: v for k, v in surveys["final"]["comparison"].items() if k != "rows"}), flush=True)
    json.dump(surveys, open(os.path.join(OUT, "surveys.json"), "w", encoding="utf-8"), indent=1, default=str)
    try: final_off = s._off_table_boxes()                  # all boxes upright on tables at the end? (fix log #102)
    except ValueError as exc: final_off = [{"error": str(exc)}]
    done = {tuple(x["route"]) for x in steps if x["status"] == "ok" and x["after"]["table"] == x["route"][1]}
    summary = {"started_utc": STAMP, "setup_boxes_reset_to_home": setup_reset, "routes_total": 16, "routes_driven_ok": len(done),
               "routes_verified": len({tuple(x["route"]) for x in steps if x["verified"]}),
               "transfer_calls": transfers, "failed_routes": failed_routes, "not_attempted": [list(r) for r in remaining],
               "colours_moved_ok": sorted({x["colour"] for x in steps if x["verified"]}), "falls": falls,
               "boxes_off_table_end": final_off,
               "routes_where_an_untouched_box_moved": [x["route"] for x in steps if x["other_boxes_moved_m"]],
               "camera_initial": {k: v for k, v in surveys["initial"]["comparison"].items() if k != "rows"},
               "camera_final": {k: v for k, v in surveys["final"]["comparison"].items() if k != "rows"}}
    json.dump(summary, open(os.path.join(OUT, "summary.json"), "w", encoding="utf-8"), indent=1, default=str)
    exp.finish(note=json.dumps({k: summary[k] for k in ("routes_driven_ok", "routes_verified", "falls")}))
    print("SUMMARY", json.dumps(summary, default=str), "OUT", OUT, flush=True)


if __name__ == "__main__":
    from orbit_mcp_server import _WebotsControllerLock
    lock = _WebotsControllerLock().acquire()
    try:
        main()
    finally:
        lock.release()
