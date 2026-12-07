"""Live check of the Webots 3D-view zoom (orbit_ros/nao/viewpoint.py) through the real MCP dispatch.

    python tools/live/zoom_live.py

Starts Webots (orbit_webots, default port or the next free one), connects one NAO session and drives the `camera` tool
through HumanoidMcpServer.call_tool. After every call it reads the REAL Viewpoint node (position, orientation,
fieldOfView) and measures:
  1. centre zoom in x3 and out x3: camera-to-subject distance falls, then rises again; no single frame jumps;
  2. cursor-centred zoom (at=[x, y, z]) in and out on three points of the room: the point stays at the same pixel
     (projected for four window sizes), the view direction does not change;
  3. limits: a huge zoom in stops at the minimum distance, a huge zoom out at the maximum; invalid input is refused;
  4. a viewpoint change made outside ORBIT (as a mouse drag or wheel turn in the Webots window writes the node) while the
     tracker runs: the tracker keeps its hands off for the hold time, then glides back without a jump; a command zoom
     afterwards starts from the view the user left.
Screenshots of the 3D view are taken before/after the zooms. Output: results_experiments/zoom_<stamp>/summary.json.
"""
import json, math, os, sys, time
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT)
os.chdir(ROOT)
import orbit_webots
from orbit_ros import ports
from orbit_ros.nao import viewpoint as vpm

OUT = os.path.join(ROOT, "results_experiments", "zoom_" + time.strftime("%Y%m%dT%H%M%SZ", time.gmtime()))
os.makedirs(OUT, exist_ok=True)
SCREENS = [(1314, 627), (1920, 1080), (800, 600), (3840, 2160)]
checks, log = [], []


def say(*a):
    line = time.strftime("%H:%M:%S ") + " ".join(str(x) for x in a)
    print(line, flush=True); log.append(line)


def check(name, ok, **info):
    checks.append({"check": name, "passed": bool(ok), **info})
    say(("PASS " if ok else "FAIL ") + name, json.dumps(info, default=str)[:220])


def pixel(pos, rot, point, width, height, fov):
    f = vpm.view_forward(rot)
    right = [f[1], -f[0], 0.0]; n = math.hypot(right[0], right[1]); right = [c / n for c in right]
    up = [right[1] * f[2] - right[2] * f[1], right[2] * f[0] - right[0] * f[2], right[0] * f[1] - right[1] * f[0]]
    v = [point[i] - pos[i] for i in range(3)]
    z = sum(v[i] * f[i] for i in range(3)); x = sum(v[i] * right[i] for i in range(3)); y = sum(v[i] * up[i] for i in range(3))
    fx = (width / 2) / math.tan(fov / 2)
    return width / 2 + fx * x / z, height / 2 - fx * y / z


started = orbit_webots.start(minimize=False)
say(f"Webots {started['status']} on port {started['port']} ({started.get('selected_by', 'runtime record')})")
os.environ.pop("WEBOTS_CONTROLLER_URL", None)

from orbit_mcp_server import _WebotsControllerLock
from orbit_ros.nao.humanoid import HumanoidSession
from orbit_ros.nao.mcp_server import HumanoidMcpServer
lock = _WebotsControllerLock().acquire()
s = HumanoidSession(sim="webots")
srv = HumanoidMcpServer(s, "zoomlive")


def call(name, args):
    r = srv.call_tool(name, args)
    return r[0] if isinstance(r, tuple) else r


def node():
    return s.nao.sup.getFromDef("ORBIT_VIEW")


def view():
    n = node()
    return (list(n.getField("position").getSFVec3f()), list(n.getField("orientation").getSFRotation()),
            n.getField("fieldOfView").getSFFloat())


def shot(label):
    r = call("capture_evidence", {"label": label, "experiment_id": os.path.basename(OUT)})
    d = ((r.get("data") or {}).get("screenshot") or {}) if isinstance(r, dict) else {}
    return d.get("screenshot")


def sample_glide(n_steps):
    """Step the simulation and record the viewpoint after every step: the largest one-step move shows a jump."""
    out = []
    for _ in range(n_steps):
        s.nao.step(1); out.append(view()[0])
    jumps = [math.dist(out[i], out[i - 1]) for i in range(1, len(out))]
    return out, (max(jumps) if jumps else 0.0)


try:
    r = call("load_scene", {"scene": "living_room"})
    phase, adoptions = ["start"], []
    _orig_adopt = s._vp._adopt_user_view
    def _logged_adopt():                                 # every view change ORBIT treats as the user's, with its size
        pos, fwd = s._vp._current_pose(); w = s._vp._written or {}
        adoptions.append({"phase": phase[0], "dpos_m": round(math.dist(pos, w["pos"]), 5) if w.get("pos") else None,
                          "dfwd": round(math.dist(fwd, w["fwd"]), 5) if w.get("fwd") else None})
        return _orig_adopt()
    s._vp._adopt_user_view = _logged_adopt
    say("load_scene ->", r.get("status"), "| tracking:", getattr(getattr(s, "_vp", None), "tracking", None))
    shots = {"start": shot("zoom_start")}

    phase[0] = "centre"
    # 1. centre zoom (static framing)
    r = call("camera", {"mode": "overview"}); say("camera overview ->", r.get("status"))
    dists = []
    for amount in ("in", "in", "in", "out", "out", "out"):
        r = call("camera", {"zoom": amount})
        z = r.get("zoom_result") or {}
        dists.append((amount, z.get("distance_before"), z.get("distance_after")))
    say("centre zoom distances:", dists)
    ins, outs = dists[:3], dists[3:]
    check("centre zoom in reduces distance", all(a is not None and b < a for _, a, b in ins), steps=ins)
    check("centre zoom out increases distance", all(a is not None and b > a for _, a, b in outs), steps=outs)
    check("in x3 then out x3 returns to the start distance", abs(outs[-1][2] - ins[0][1]) < 0.05,
          start=ins[0][1], end=outs[-1][2])
    shots["centre_zoomed"] = shot("zoom_centre_done")

    phase[0] = "cursor"
    # 2. cursor-centred zoom on three points
    points = {"table_1": [6.2, 5.1, 0.75], "floor": [4.0, 3.0, 0.0], "sofa": [3.4, 2.2, 0.5]}
    r = call("camera", {"mode": "overview"})
    for label, p in points.items():
        for amount in ("in", "in", "out"):
            pos0, rot0, fov = view()
            px0 = [pixel(pos0, rot0, p, w, h, fov) for w, h in SCREENS]
            r = call("camera", {"zoom": amount, "at": p})
            pos1, rot1, _ = view()
            px1 = [pixel(pos1, rot1, p, w, h, fov) for w, h in SCREENS]
            drift = max(math.dist(a, b) for a, b in zip(px0, px1))
            turned = math.dist(vpm.view_forward(rot0), vpm.view_forward(rot1))
            d0, d1 = math.dist(pos0, p), math.dist(pos1, p)
            check(f"cursor zoom {amount} at {label}: point stays under the cursor", r.get("status") == "ok" and drift < 1.0
                  and turned < 1e-3 and ((d1 < d0) if amount == "in" else (d1 > d0)),
                  pixel_drift=round(drift, 3), direction_change=round(turned, 6), dist=(round(d0, 3), round(d1, 3)),
                  pixel_1314x627=[round(v, 1) for v in px1[0]])
    shots["cursor_zoomed"] = shot("zoom_cursor_done")

    phase[0] = "limits"
    # 3. limits and invalid input
    p = points["table_1"]
    r = call("camera", {"zoom": 0.001, "at": p}); d_min = math.dist(view()[0], p)
    check("zoom in stops at the minimum distance", abs(d_min - vpm.ANCHOR_MIN_DIST) < 0.02 or view()[0][2] <= vpm.CAM_FLOOR_Z + 0.01,
          distance=round(d_min, 3), minimum=vpm.ANCHOR_MIN_DIST)
    shots["closest"] = shot("zoom_closest")
    r = call("camera", {"zoom": 1000, "at": p}); d_max = math.dist(view()[0], p)
    check("zoom out stops at the maximum distance", d_max <= vpm.ZOOM_DIST_MAX + 0.02, distance=round(d_max, 3), maximum=vpm.ZOOM_DIST_MAX)
    before = view()[0]
    bad = [call("camera", {"zoom": a}) for a in ("sideways", -2, 0)] + [call("camera", {"zoom": "in", "at": ["a", 1]})]
    check("invalid zoom input is refused and the view does not move",
          all(b.get("status") == "error" for b in bad) and math.dist(before, view()[0]) < 1e-6,
          replies=[(b.get("status"), b.get("detail")) for b in bad])

    phase[0] = "user"
    # 4. user view change while tracking
    call("camera", {"mode": "reset"}); call("load_scene", {"scene": "living_room"})
    vp = s._vp
    if not vp.tracking: vp.track_start()
    s.nao.step(20)
    pos_t, rot_t, _ = view()
    user_pos = [pos_t[0] + 0.8, pos_t[1] - 0.6, pos_t[2] - 0.4]   # what a wheel turn plus a drag in the window does
    node().getField("position").setSFVec3f(user_pos)
    # the hold is measured in wall time (the user's mouse works in wall time); sample for 80 % of it
    t_wall, kept = time.time(), []
    while time.time() - t_wall < 0.8 * vpm.USER_HOLD_S:
        s.nao.step(1); kept.append(view()[0])
    held = max(math.dist(q, user_pos) for q in kept)
    check("tracker leaves the user's view alone during the hold", held < 1e-3, steps=len(kept),
          wall_s=round(time.time() - t_wall, 1), hold_s=vpm.USER_HOLD_S, max_change_m=round(held, 5))
    glide, jump = sample_glide(int(6.0 / (s.nao.dt / 1000.0)))
    moved = math.dist(glide[-1], user_pos)
    check("after the hold the tracker glides back without a jump", moved > 0.05 and jump < 0.25,
          moved_m=round(moved, 3), largest_step_m=round(jump, 4), user_moves=vp.user_moves)
    shots["after_glide"] = shot("zoom_after_user_glide")
    vp.track_stop()
    pos_u = [glide[-1][0] - 0.5, glide[-1][1] + 0.4, glide[-1][2] + 0.3]
    node().getField("position").setSFVec3f(pos_u); s.nao.step(2)
    r = call("camera", {"zoom": "in"}); z = r.get("zoom_result") or {}
    check("command zoom after a user move starts from the user's view", r.get("status") == "ok"
          and z.get("distance_after") is not None and z["distance_after"] < z["distance_before"]
          and math.dist(view()[0], pos_u) < z["distance_before"],
          distance=(z.get("distance_before"), z.get("distance_after")))
    rot_u = view()[1]
    r2 = call("camera", {"zoom": "out"}); z2 = r2.get("zoom_result") or {}
    check("further command zooms keep the user's view direction", r2.get("status") == "ok"
          and math.dist(vpm.view_forward(rot_u), vpm.view_forward(view()[1])) < 1e-3
          and z2.get("distance_after", 0) > z2.get("distance_before", 1e9), distance=(z2.get("distance_before"), z2.get("distance_after")))
    shots["user_view_zoomed"] = shot("zoom_user_view")
    say("view changes taken as the user's:", adoptions)
finally:
    passed = sum(c["passed"] for c in checks)
    summary = {"port": started["port"], "checks": checks, "passed": passed, "failed": len(checks) - passed,
               "screenshots": locals().get("shots"), "user_view_adoptions": locals().get("adoptions"), "log": log}
    json.dump(summary, open(os.path.join(OUT, "summary.json"), "w"), indent=1, default=str)
    lock.release()
    stopped = orbit_webots.stop() if started["status"] == "started" else {"status": "left running (not started by this test)"}
    say(f"RESULT: {passed}/{len(checks)} checks passed | Webots {stopped.get('status')}, port free: {stopped.get('port_free')} | {OUT}")
