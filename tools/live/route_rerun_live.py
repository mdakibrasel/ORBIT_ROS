"""Live rerun of the routes that failed in a box_routes run, from the layout that run left behind (no reset).

    python tools/live/route_rerun_live.py <box_routes run dir> [route ...]     route = a-b:colour, e.g. 2-1:blue 2-4:red

1. Measure every box (Supervisor) and survey all tables with the camera.
2. Guard check (fix log #104): for every upright box standing OFF its slot, find a pickup it blocks (a box within the
   wrist clearance on the robot's left of it, i.e. the off-slot box is on that box's wrist side) and request that
   transfer through MCP once: it must be refused before anything moves (status rejected, reason wrist_side_neighbour,
   no box moved > 1 mm).
3. Tidy: each off-slot box is moved by the NAO into a free slot of its own table (same-table transfer; the tool picks
   the slot). Verified like a route.
4. Rerun each failed route (from the run's summary.json, or the routes given), up to 2 tries each while the box is
   still upright on its source table. Verified by the Supervisor (on the destination, in a slot within 20 mm, yaw within
   20 degrees, upright, hand unlocked, no other box moved > 5 mm) and the camera (survey_boxes of the destination reports
   the colour in that slot).
5. Final measurement and camera survey. Every grasp attempt's measured geometry is saved (grasp_attempts.json).
Writes results_experiments/route_rerun_<stamp>/
"""
import json, math, os, sys, time
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT); os.chdir(ROOT)
from orbit_ros import live_status
from orbit_ros.nao import house
from orbit_ros.nao.humanoid import HumanoidSession
from orbit_ros.nao.mcp_server import HumanoidMcpServer
from orbit_ros.nao.table_manipulation import facing_yaw, pickup_wrist_neighbours
from tools.live.box_routes_live import call, compare_survey
from tools.live.slot_layout_live import TABLE, YAW_MAX_DEG, OTHERS_MAX_M, measure

STAMP = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime())
OUT = os.path.join("results_experiments", f"route_rerun_{STAMP}")


def object_name(v):
    return f"{v['colour']} box"


def verify(srv, s, m, m2, box, a, b, r, same_table_from_slot=None):
    after = m2[box]
    others = {n: round(math.dist(m[n]["center"], m2[n]["center"]), 4) for n in m if n != box
              and math.dist(m[n]["center"], m2[n]["center"]) > OTHERS_MAX_M}
    try: locked = bool(s.nao.hand_connector().isLocked())
    except Exception: locked = None
    neigh_ok = all(math.dist(after["center"][:2], x["center"][:2]) >= 0.055 for k, x in m2.items()
                   if k != box and x["table"] == after["table"] and after["table"] is not None)
    sup_ok = (r.get("status") == "ok" and neigh_ok and after["table"] == b and after["slot"] is not None and after["upright"]
              and (after["yaw_off_deg"] or 0) <= YAW_MAX_DEG and not locked and not others
              and (same_table_from_slot is None or after["slot"] != same_table_from_slot))
    cam = call(srv, "survey_boxes", {"table": b}) if after["table"] == b else None
    cam_slots = {x["slot"]: x.get("colour") for t in ((cam or {}).get("data") or {}).get("tables", []) for x in t["boxes"]}
    cam_ok = None if cam is None else cam_slots.get(after["slot"]) == m[box]["colour"]
    neigh = [round(math.dist(after["center"][:2], x["center"][:2]), 4) for k, x in m2.items()
             if k != box and x["table"] == after["table"] and after["table"] is not None]
    return {"min_neighbour_centre_m": min(neigh) if neigh else None,
            "neighbour_clear": (min(neigh) >= 0.055) if neigh else True,       # SLOT_CLEARANCE_M 0.03 edge to edge
            "after": after, "after_slot": after["slot"], "after_table": after["table"], "slot_error_m": after["slot_error_m"],
            "yaw_off_deg": after["yaw_off_deg"], "hand_connector_locked": locked, "other_boxes_moved_m": others,
            "camera_slot_colours_dest": cam_slots, "camera_confirms": cam_ok, "supervisor_ok": sup_ok,
            "verified": bool(sup_ok and cam_ok)}


def transfer(srv, s, colour, a, b, box):
    """MCP when the colour is unique on the source table, else the session call with the box's name."""
    m = measure(s)
    unique = sum(1 for v in m.values() if v["table"] == a and v["colour"] == colour) == 1
    args = {"colour": colour, "from_table": a, "to_table": b, "experimental": True}
    r = call(srv, "transfer_chocolate_box", args) if unique else s._t_transfer_chocolate_box(colour, a, b, True, box_name=box)
    held = 0
    while r.get("status") != "ok" and s._carry_state is not None and held < 2:
        held += 1
        r = call(srv, "transfer_chocolate_box", args) if unique else s._t_transfer_chocolate_box(colour, a, b, True, box_name=box)
    return r, ("mcp" if unique else "session_call_with_box_name")


def main():
    run_dir = sys.argv[1]
    os.makedirs(OUT, exist_ok=True)
    s = HumanoidSession(sim="webots", log_dir=False)
    srv = HumanoidMcpServer(s, "route_rerun_live")
    s.load_scene("living_room")                     # no box reset: the layout the route run left is the test condition
    summary_src = json.load(open(os.path.join(run_dir, "summary.json"), encoding="utf-8")) if os.path.exists(
        os.path.join(run_dir, "summary.json")) else {}
    if len(sys.argv) > 2:
        wanted = [(int(x.split(":")[0].split("-")[0]), int(x.split(":")[0].split("-")[1]), x.split(":")[1]) for x in sys.argv[2:]]
    else:
        steps = [json.loads(l) for l in open(os.path.join(run_dir, "steps.jsonl"), encoding="utf-8")]
        wanted = []
        for a, b in summary_src.get("failed_routes", []):
            col = next((x["colour"] for x in steps if x["route"] == [a, b] and x["status"] != "ok"), None)
            wanted.append((a, b, col))
        if not summary_src:                         # run interrupted before its summary: failed routes from steps.jsonl
            done = {(tuple(x["route"]), x.get("colour")) for x in steps if x.get("verified")}
            for x in steps:
                key = (x["route"][0], x["route"][1], x.get("colour"))
                if not x.get("verified") and (tuple(x["route"]), x.get("colour")) not in done and key not in wanted:
                    wanted.append(key)
    exp = live_status.Experiment(f"route_rerun_{STAMP}", "rerun of failed box routes", planned=len(wanted),
                                 out_dir=OUT, groups=("guard", "tidy", "route"))
    log = open(os.path.join(OUT, "steps.jsonl"), "w", encoding="utf-8")
    rows = []

    def record(row):
        rows.append(row); log.write(json.dumps(row, default=str) + "\n"); log.flush()
        print(json.dumps({k: row.get(k) for k in ("kind", "route", "colour", "status", "after_slot", "slot_error_m",
                                                  "yaw_off_deg", "verified", "message")}, default=str)[:600], flush=True)

    m0 = measure(s)
    sv0 = call(srv, "survey_boxes", {})
    surveys = {"initial": {"survey": sv0, "comparison": compare_survey(sv0, m0), "supervisor": m0}}
    off = {n: v for n, v in m0.items() if v["table"] is not None and v["slot"] is None and v["upright"]}
    print("INITIAL off-slot:", json.dumps({n: [v["colour"], v["table"], v["center"]] for n, v in off.items()}), flush=True)
    print("SURVEY initial", json.dumps({k: v for k, v in surveys["initial"]["comparison"].items() if k != "rows"}), flush=True)

    # 2. guard check: one blocked pickup per off-slot box
    for n, v in off.items():
        t = v["table"]
        victims = [(k, x) for k, x in m0.items() if x["table"] == t and k != n and x["upright"]
                   and pickup_wrist_neighbours(x["center"], [{"x": v["center"][0], "y": v["center"][1]}], facing_yaw(TABLE[t]))]
        victims = [(k, x) for k, x in victims if sum(1 for y in m0.values() if y["table"] == t and y["colour"] == x["colour"]) == 1]
        if not victims: continue
        k, x = victims[0]
        dest = next(d for d in TABLE if d != t)
        m = measure(s)
        r = call(srv, "transfer_chocolate_box", {"colour": x["colour"], "from_table": t, "to_table": dest, "experimental": True})
        m2 = measure(s)
        moved = {q: round(math.dist(m[q]["center"], m2[q]["center"]), 4) for q in m if math.dist(m[q]["center"], m2[q]["center"]) > 0.001}
        ok = (r.get("status") == "rejected" and (r.get("data") or {}).get("reason") == "wrist_side_neighbour" and not moved)
        record({"kind": "guard", "route": [t, dest], "colour": x["colour"], "blocked_by": [v["colour"], v["center"]],
                "status": r.get("status"), "message": r.get("message"), "boxes_moved_m": moved, "verified": ok})
        exp.cycle(f"guard {x['colour']} {t}", ok, group="guard")

    # 3. tidy every off-slot box into a free slot of its own table
    for n, v in off.items():
        t = v["table"]
        for attempt in range(2):
            m = measure(s)
            if m[n]["slot"] is not None: break
            r, how = transfer(srv, s, v["colour"], t, t, n)
            m2 = measure(s)
            row = {"kind": "tidy", "route": [t, t], "colour": v["colour"], "box": n, "attempt": attempt + 1, "how": how,
                   "status": r.get("status"), "message": r.get("message"), "before": m[n],
                   **verify(srv, s, m, m2, n, t, t, r)}
            record(row)
            exp.cycle(f"tidy {v['colour']} {t}", row["verified"], group="tidy")
            if row["verified"] or s._carry_state is not None or not (m2[n]["table"] == t and m2[n]["upright"]): break
        if s._carry_state is not None:
            print("HELD: run ended", flush=True); break

    # 4. failed routes again
    for a, b, colour in wanted:
        if s._carry_state is not None: break
        for attempt in range(2):
            m = measure(s)
            cands = [k for k, x in m.items() if x["table"] == a and x["colour"] == colour and x["upright"]]
            if len(cands) != 1:
                record({"kind": "route", "route": [a, b], "colour": colour, "status": "skipped",
                        "message": f"{len(cands)} upright {colour} boxes on table {a}", "verified": False}); break
            box = cands[0]
            n_attempts = len(s.grasp_attempts)
            r, how = transfer(srv, s, colour, a, b, box)
            m2 = measure(s)
            row = {"kind": "route", "route": [a, b], "colour": colour, "box": box, "attempt": attempt + 1, "how": how,
                   "status": r.get("status"), "message": r.get("message"), "result_data": r.get("data"), "before": m[box],
                   "grasps": s.grasp_attempts[n_attempts:],
                   **verify(srv, s, m, m2, box, a, b, r, same_table_from_slot=m[box]["slot"] if a == b else None)}
            row["robot_pose"] = s._pose()
            record(row)
            if row["verified"] or s._carry_state is not None or row["robot_pose"]["fallen"]: break
            if not (m2[box]["table"] == a and m2[box]["upright"]): break
        exp.cycle(f"{colour} {a}->{b}", rows[-1]["verified"], group="route")
        if s._pose()["fallen"]:
            print("FALL: run ended", flush=True); break
    log.close()

    mf = measure(s)
    svf = call(srv, "survey_boxes", {})
    surveys["final"] = {"survey": svf, "comparison": compare_survey(svf, mf), "supervisor": mf}
    json.dump(surveys, open(os.path.join(OUT, "surveys.json"), "w", encoding="utf-8"), indent=1, default=str)
    json.dump(s.grasp_attempts, open(os.path.join(OUT, "grasp_attempts.json"), "w", encoding="utf-8"), indent=1, default=str)
    try: off_table = s._off_table_boxes()
    except ValueError as exc: off_table = [{"error": str(exc)}]
    summary = {"started_utc": STAMP, "source_run": run_dir, "routes_requested": wanted,
               "guard_checks": [(r["colour"], r["verified"]) for r in rows if r["kind"] == "guard"],
               "tidy": [(r["colour"], r["attempt"], r["verified"]) for r in rows if r["kind"] == "tidy"],
               "routes": [(r["route"], r["colour"], r.get("attempt"), r["status"], r["verified"]) for r in rows if r["kind"] == "route"],
               "final_off_slot": {n: [v["colour"], v["table"], v["center"]] for n, v in mf.items()
                                  if v["table"] is None or v["slot"] is None or not v["upright"]
                                  or (v["yaw_off_deg"] or 0) > YAW_MAX_DEG},
               "boxes_off_table_end": off_table, "grasp_attempts": len(s.grasp_attempts),
               "camera_final": {k: v for k, v in surveys["final"]["comparison"].items() if k != "rows"}}
    json.dump(summary, open(os.path.join(OUT, "summary.json"), "w", encoding="utf-8"), indent=1, default=str)
    exp.finish(note=json.dumps({"routes": summary["routes"]}, default=str)[:300])
    print("SUMMARY", json.dumps(summary, default=str), "OUT", OUT, flush=True)


if __name__ == "__main__":
    from orbit_mcp_server import _WebotsControllerLock
    lock = _WebotsControllerLock().acquire()
    try:
        main()
    finally:
        lock.release()
