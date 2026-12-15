"""Experiment SETUP only (never during a test): put every chocolate box back at its world-file home, upright.

Same reset the transfer matrix (tools/live/transfer_matrix_live.py) has always done before its first step. It is run
before the measured part of a live test, after load_scene (which releases a box left in the hand), so a test does not
start from a layout that an earlier crashed run left behind (a tipped or dropped box). Returns what was changed, so the
setup is recorded in the test's output: {box: {"from": centre before, "to": home centre}} for every box moved > 5 mm.
"""
import math
from orbit_ros.nao import house


def reset_boxes_to_home(s):
    s.nao.release_held_box(force=True)      # a lock left by an earlier process reads "unlocked" here (fix log #92)
    nodes = s.nao._named_root_nodes()
    before = {}
    for i, it in enumerate(house.ITEMS):
        if it["label"].endswith("chocolate box"):
            name = f"{it['label'].replace(' ', '_')}_{i}"
            before[name] = (nodes[name], it, s.nao._box_center(nodes[name]))
    for name, (n, it, _c) in before.items():
        n.getField("translation").setSFVec3f([it["x"], it["y"], it["z"]])
        n.getField("rotation").setSFRotation([0, 0, 1, math.radians(it["rot"])])
        n.resetPhysics()
    s.nao.step(10)
    s.nao.step(max(1, int(1000 / s.nao.dt)))  # 1 s: anything still attached would pull its box away again
    changed, not_home = {}, {}
    for name, (n, it, c) in before.items():
        c2 = s.nao._box_center(n)
        if math.dist(c, c2) > 0.005:
            changed[name] = {"from": [round(v, 4) for v in c], "to": [round(v, 4) for v in c2]}
        home = (it["x"], it["y"], house.CHOCOLATE_BOX_CENTER_Z)
        if math.dist(c2, home) > 0.005:
            not_home[name] = [round(v, 4) for v in c2]
    if not_home:
        raise RuntimeError(f"setup reset failed, boxes not at home after 1 s: {not_home}")
    return changed
