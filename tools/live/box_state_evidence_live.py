"""Record where every chocolate box is in the running ORBIT Webots, without moving anything.

    python tools/live/box_state_evidence_live.py [--tag NAME]

Attaches as the robot's controller WITHOUT loading a scene (no robot placement, no stray-box release, no box moved) and
writes, from the Supervisor: every chocolate box's centre, its tilt (rotation R22), what holds it up
(house.box_support: a table label, "floor" or None = in the air / in the hand), whether it is near the robot's right
hand, and the robot's pose. Every box that is not on a table (floor, in the air, tipped) is photographed from above and
from the side (Supervisor.exportImage of the 3D view). Output: results_experiments/box_state_<tag>_<stamp>/
"""
import argparse, json, math, os, sys, time
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT); os.chdir(ROOT)
sys.path.insert(0, os.path.join(ROOT, "tools", "live"))

ap = argparse.ArgumentParser(); ap.add_argument("--tag", default="now"); a = ap.parse_args()
OUT = os.path.join(ROOT, "results_experiments", f"box_state_{a.tag}_" + time.strftime("%Y%m%dT%H%M%SZ", time.gmtime()))
os.makedirs(OUT, exist_ok=True)

from lighting_live import rot_matrix, axis_angle
from orbit_ros.nao.humanoid import HumanoidSession
from orbit_ros.nao import house
from orbit_ros.nao.screenshot import capture_supervisor

s = HumanoidSession(sim="webots", log_dir=False, memory=False)
nao = s.nao; sup = nao.sup
if getattr(s, "_vp", None) is not None: s._vp.hold()
nodes = nao._named_root_nodes()
try: hand = nao._right_grasp_center()
except Exception: hand = None
x, y, yaw, fallen = nao.pose()
R = {"sim_t": round(sup.getTime(), 2), "robot": {"x": round(x, 3), "y": round(y, 3), "yaw_deg": round(yaw, 1), "fallen": fallen,
     "room": house.room_of(x, y), "right_grasp_center": None if hand is None else [round(v, 4) for v in hand]}, "boxes": []}
for i, item in enumerate(house.ITEMS):
    if not item["label"].endswith(" chocolate box"): continue
    name = f"{item['label'].replace(' ', '_')}_{i}"
    node = nodes.get(name)
    if node is None: R["boxes"].append({"name": name, "missing": True}); continue
    c = node.getPosition(); r22 = node.getOrientation()[8]
    sup_label = house.box_support(*c)
    R["boxes"].append({"name": name, "colour": item["label"].split()[0], "world_home": [item["x"], item["y"]],
                       "center": [round(v, 4) for v in c], "R22": round(r22, 4), "upright": r22 >= 0.9,
                       "support": sup_label, "room": house.room_of(c[0], c[1]),
                       "dist_to_hand_m": None if hand is None else round(math.dist(c, hand), 3),
                       "off_table": not (isinstance(sup_label, str) and sup_label.startswith("table"))})
fov_f = sup.getFromDef("ORBIT_VIEW").getField("fieldOfView"); pos_f = sup.getFromDef("ORBIT_VIEW").getField("position")
rot_f = sup.getFromDef("ORBIT_VIEW").getField("orientation"); fov0 = fov_f.getSFFloat()
try:
    for b in R["boxes"]:
        if b.get("missing") or not b["off_table"]: continue
        c = b["center"]
        shots = {"top": ((c[0], c[1] - 0.01, c[2] + 1.6), (c[0], c[1], c[2])),
                 "side": ((c[0] - 1.3, c[1] - 1.3, 1.1), (c[0], c[1], c[2]))}
        b["photos"] = []
        for k, (cam, tgt) in shots.items():
            yw = math.degrees(math.atan2(tgt[1] - cam[1], tgt[0] - cam[0]))
            pt = math.degrees(math.atan2(cam[2] - tgt[2], math.hypot(tgt[0] - cam[0], tgt[1] - cam[1])))
            pos_f.setSFVec3f(list(cam)); rot_f.setSFRotation(axis_angle(rot_matrix(yw, pt))); fov_f.setSFFloat(0.9)
            nao.step(10); pos_f.setSFVec3f(list(cam)); rot_f.setSFRotation(axis_angle(rot_matrix(yw, pt))); nao.step(3)
            p = os.path.join(OUT, f"{b['name']}_{k}.png"); capture_supervisor(sup, p); b["photos"].append(os.path.basename(p))
finally:
    fov_f.setSFFloat(fov0)
    if getattr(s, "_vp", None) is not None: s._vp.release()
    json.dump(R, open(os.path.join(OUT, "box_state.json"), "w"), indent=1)
    for b in R["boxes"]:
        if not b.get("missing") and b["off_table"]: print("OFF TABLE", json.dumps(b), flush=True)
    print("robot", json.dumps(R["robot"]), "\nOUT", OUT, flush=True)
    os._exit(0)
