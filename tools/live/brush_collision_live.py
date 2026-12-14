"""Live check of NAO and its cleaning brush against walls and furniture during real cleaning in Webots.

Every simulation step (a wrapper around Supervisor.step, so nothing is skipped) it reads from Webots itself:
  - the robot's position and heading, and how far it moved in that step (a jump > JUMP_M in one 16-32 ms step would be a
    teleport or a position reset; walking moves a few millimetres per step),
  - the brush node's real position and heading: its offset from where the robot carries it (0.32 m straight ahead) and its own
    per-step jump,
  - the brush plate's gap to every wall and furniture footprint of the house map (negative = the plate is inside it),
  - every 4th step, the robot's contact points (Node.getContactPoints): the floor touches the soles at z ~ 0, so a contact
    point higher than CONTACT_Z_M is the body touching a wall or furniture (recorded with the robot part and the height).
Before the task it also compares every furniture node in the running world with the map the planner uses (position and
heading), so the planner's obstacles are where the physical objects are.

  --phase before   the brush placed once per motion and no brush check in the guard (the code before the fix, restored in
                   this process only by patching the session; production code has no switch for it)
  --phase after    the working tree as it is

    python tools/live/brush_collision_live.py --phase after --tasks house

Writes results_experiments/brush_<phase>_<stamp>/{summary.json, events.jsonl, screenshots/}.
"""
import argparse, json, math, os, sys, time
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT)

JUMP_M = 0.05
CONTACT_EVERY = 4
CONTACT_Z_M = 0.03
TASKS = {
    "room": [("clean_living_room", "clean_room", {"room": "living_room", "pattern": "quick", "mode": "vacuum"})],
    "house": [("clean_house", "clean_house", {"pattern": "quick", "mode": "vacuum"})],
}


def yaw_of(R):
    return math.atan2(R[3], R[0])


def world_alignment(sup, house):
    """Furniture in the running world vs the planner's map: {checked, max_offset_m, max_heading_deg, mismatches}."""
    children = sup.getRoot().getField("children")
    by_name = {}
    for i in range(children.getCount()):
        n = children.getMFNode(i)
        f = n.getField("name") if n is not None else None
        if f is not None: by_name[f.getSFString()] = n
    worst_d = worst_a = 0.0; bad = []; checked = 0
    for k, it in enumerate(house.ITEMS):
        n = by_name.get(f"{it['label'].replace(' ', '_')}_{k}")
        if n is None or not it["obstacle"]: continue
        checked += 1
        p = n.getPosition()
        d = math.hypot(p[0] - it["x"], p[1] - it["y"])
        a = abs((math.degrees(yaw_of(n.getOrientation())) - it["rot"] + 180) % 360 - 180)
        a = min(a, abs(a - 180))                         # a box footprint is the same turned by 180 degrees
        worst_d, worst_a = max(worst_d, d), max(worst_a, a)
        if d > 0.02 or a > 2: bad.append({"item": it["label"], "offset_m": round(d, 3), "heading_deg": round(a, 1)})
    return {"checked": checked, "max_offset_m": round(worst_d, 3), "max_heading_deg": round(worst_a, 1), "mismatches": bad}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--phase", choices=("before", "after"), required=True)
    ap.add_argument("--tasks", choices=tuple(TASKS), default="room")
    a = ap.parse_args()
    stamp = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime())
    out = os.path.join(ROOT, "results_experiments", f"brush_{a.phase}_{a.tasks}_{stamp}")
    os.makedirs(os.path.join(out, "screenshots"), exist_ok=True)
    from orbit_ros.nao import humanoid, house
    from orbit_ros.nao.humanoid import HumanoidSession, HumanoidGuard, BRUSH_D, BRUSH_HALF_LEN, BRUSH_HALF_W
    from orbit_ros.nao.screenshot import capture_supervisor

    if a.phase == "before":
        # the code before the fix: the guard ignores the plate, the brush is placed only at the end of each motion
        HumanoidGuard.turn_check = lambda self, *args, **kw: None
        HumanoidGuard._plate_veto = lambda self, *args, **kw: None
        HumanoidSession.CLEAR_BRUSH = HumanoidSession.CLEAR

    s = HumanoidSession(sim="webots", log_dir=False)
    s.load_scene("living_room")
    nao, sup = s.nao, s.nao.sup
    if a.phase == "before":
        cls = type(nao)
        def step_without_brush_sync(self, n=1):                    # WebotsNao.step as it was: no per-step brush placement
            for _ in range(n):
                if self.sup.step(self.dt) == -1: raise RuntimeError("Webots simulation ended")
                if getattr(self, "_ear_animation", False): self._animate_ears()
                if self.view_hook is not None:
                    self._view_steps += 1
                    if self._view_steps % 4 == 0:
                        try: self.view_hook()
                        except Exception: self.view_hook = None
        cls.step = step_without_brush_sync
    alignment = world_alignment(sup, house)
    print("world vs map:", json.dumps(alignment), flush=True)

    probe = HumanoidGuard(); probe.brush = (BRUSH_D, BRUSH_HALF_LEN, BRUSH_HALF_W)
    obstacles = house.obstacles(); room = (house.W, house.H)
    ev = open(os.path.join(out, "events.jsonl"), "w", encoding="utf-8")
    st = {"task": None, "n": 0, "last_robot": None, "last_brush": None, "steps": 0, "deployed_steps": 0,
          "robot_jumps": 0, "brush_jumps": 0, "max_robot_step_m": 0.0, "max_brush_step_m": 0.0, "max_brush_offset_m": 0.0,
          "penetrating_steps": 0, "min_plate_gap_m": float("inf"), "worst": None, "contacts": {}, "shots": 0}
    names = {}
    brush_node = sup.getFromDef("NAO_CLEANING_BRUSH")
    real_step = sup.step

    def deployed():
        return nao.brush_mode not in (None, "off")

    def sample():
        st["steps"] += 1
        p = nao.node.getPosition(); yaw = yaw_of(nao.node.getOrientation())
        if st["last_robot"] is not None:
            d = math.hypot(p[0] - st["last_robot"][0], p[1] - st["last_robot"][1])
            st["max_robot_step_m"] = max(st["max_robot_step_m"], d)
            if d > JUMP_M:
                st["robot_jumps"] += 1
                ev.write(json.dumps({"event": "robot_jump", "task": st["task"], "t": sup.getTime(), "m": round(d, 3), "at": p[:2]}) + "\n")
        st["last_robot"] = p
        if deployed() and brush_node is not None:
            st["deployed_steps"] += 1
            b = brush_node.getPosition(); byaw = yaw_of(brush_node.getOrientation())
            want = (p[0] + BRUSH_D * math.cos(yaw), p[1] + BRUSH_D * math.sin(yaw))
            st["max_brush_offset_m"] = max(st["max_brush_offset_m"], math.hypot(b[0] - want[0], b[1] - want[1]))
            if st["last_brush"] is not None:
                d = math.hypot(b[0] - st["last_brush"][0], b[1] - st["last_brush"][1])
                st["max_brush_step_m"] = max(st["max_brush_step_m"], d)
                if d > JUMP_M:
                    st["brush_jumps"] += 1
                    ev.write(json.dumps({"event": "brush_jump", "task": st["task"], "t": sup.getTime(), "m": round(d, 3)}) + "\n")
            st["last_brush"] = b
            # the plate where Webots really has it (_plate_gap takes the carrying pose: step back from the plate centre)
            gap, what = probe._plate_gap(b[0] - BRUSH_D * math.cos(byaw), b[1] - BRUSH_D * math.sin(byaw), byaw, room, obstacles, [])
            if gap < st["min_plate_gap_m"]:
                st["min_plate_gap_m"] = gap
                st["worst"] = {"task": st["task"], "t": round(sup.getTime(), 2), "gap_m": round(gap, 3),
                               "with": what if isinstance(what, str) else what.get("label"), "brush": [round(v, 3) for v in b[:2]]}
            if gap < 0:
                st["penetrating_steps"] += 1
                if st["penetrating_steps"] <= 200:
                    ev.write(json.dumps({"event": "plate_overlap", "task": st["task"], "t": round(sup.getTime(), 2), "gap_m": round(gap, 3),
                                         "with": what if isinstance(what, str) else what.get("label")}) + "\n")
                if st["shots"] < 4 and gap < -0.03:
                    st["shots"] += 1
                    capture_supervisor(sup, os.path.join(out, "screenshots", f"brush_{a.phase}_overlap_{st['shots']}.png"))
        else:
            st["last_brush"] = None
        if st["steps"] % CONTACT_EVERY == 0:
            for c in nao.node.getContactPoints(True) or []:
                if c.point[2] <= CONTACT_Z_M: continue                 # sole on the floor
                part = names.get(c.node_id)
                if part is None:
                    n = sup.getFromId(c.node_id); f = n.getField("name") if n is not None else None
                    part = names[c.node_id] = f.getSFString() if f is not None else str(c.node_id)
                key = f"{part}@{house.room_of(c.point[0], c.point[1])}"
                if key not in st["contacts"]:
                    ev.write(json.dumps({"event": "body_contact", "task": st["task"], "t": round(sup.getTime(), 2), "part": part,
                                         "point": [round(v, 3) for v in c.point]}) + "\n")
                st["contacts"][key] = st["contacts"].get(key, 0) + 1

    def step(dt):
        r = real_step(dt)
        if r != -1 and st["task"] is not None: sample()
        return r
    sup.step = step

    rows = []
    for task_id, tool, args in TASKS[a.tasks]:
        st.update(task=task_id, last_robot=None, last_brush=None)
        w0 = time.time()
        res = s.robot_call(tool, args)
        capture_supervisor(sup, os.path.join(out, "screenshots", f"brush_{a.phase}_{task_id}_end.png"))
        data = res.get("data") or {}
        rows.append({"task": task_id, "status": res.get("status"), "message": str(res.get("message", ""))[:200],
                     "wall_s": round(time.time() - w0, 1), "vetoes": s.calls.get("vetoed"), "replans": s.replans,
                     "coverage": {k: data.get(k) for k in ("coverage_pct", "rooms_swept", "cells_covered") if k in data}})
        print(json.dumps(rows[-1]), flush=True)
    st["task"] = None; ev.close()
    summary = {"phase": a.phase, "tasks": a.tasks, "started_utc": stamp, "world_vs_map": alignment,
               "steps": st["steps"], "brush_deployed_steps": st["deployed_steps"],
               "robot_jumps_over_5cm": st["robot_jumps"], "max_robot_step_m": round(st["max_robot_step_m"], 4),
               "brush_jumps_over_5cm": st["brush_jumps"], "max_brush_step_m": round(st["max_brush_step_m"], 4),
               "max_brush_offset_from_carried_pose_m": round(st["max_brush_offset_m"], 4),
               "plate_overlap_steps": st["penetrating_steps"],
               "min_plate_gap_m": round(st["min_plate_gap_m"], 3) if st["min_plate_gap_m"] != float("inf") else None,
               "worst_plate_gap": st["worst"], "robot_contacts_above_floor": st["contacts"],
               "collisions_counted_by_session": getattr(s, "collisions", None), "results": rows}
    with open(os.path.join(out, "summary.json"), "w", encoding="utf-8") as f:
        json.dump(summary, f, indent=1)
    print(json.dumps({k: v for k, v in summary.items() if k != "results"}), flush=True)
    print("->", out)


if __name__ == "__main__":
    main()
