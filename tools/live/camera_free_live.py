"""Live check of the display camera after the 6 Dec 2026 changes: tracking framing and free camera navigation.

    python tools/live/camera_free_live.py

Starts Webots (orbit_webots: default port or the next free one), drives one NAO session through the real MCP dispatch and
reads the REAL Viewpoint node (position, orientation, fieldOfView) every 4 simulation steps.
  1. tracking (`follow`, started by load_scene) while the robot walks to the kitchen: where the robot (feet and head) is in
     the 1314 x 627 view; share of samples with the robot entirely left of the device overlays (x < 1120) and in view;
  2. `camera free`: the view is changed from outside ORBIT for 20 s (as Webots writes it while the mouse drags), meanwhile a
     walk command and a load_scene run; ORBIT must not change the view at any sample, and load_scene must not start tracking;
  3. real mouse input: right drag, left drag and wheel messages posted to the Webots 3D window (PostMessage: the user's
     own cursor is not moved); the viewpoint is read before and after each;
  4. `camera follow`: tracking takes the view again.
Screenshots of the 3D view at each stage. Output: results_experiments/camera_free_<stamp>/summary.json
"""
import ctypes, json, math, os, sys, time
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT); os.chdir(ROOT)
import orbit_webots
from orbit_ros.nao import viewpoint as vpm

OUT = os.path.join(ROOT, "results_experiments", "camera_free_" + time.strftime("%Y%m%dT%H%M%SZ", time.gmtime()))
os.makedirs(OUT, exist_ok=True)
W, H, FREE_X = 1314, 627, 1120
checks, log, shots = [], [], {}


def say(*a):
    line = time.strftime("%H:%M:%S ") + " ".join(str(x) for x in a)
    print(line, flush=True); log.append(line)


def check(name, ok, **info):
    checks.append({"check": name, "passed": bool(ok), **info})
    say(("PASS " if ok else "FAIL ") + name, json.dumps(info, default=str)[:260])


def pixel(pos, rot, point, fov):
    f = vpm.view_forward(rot)
    right = [f[1], -f[0], 0.0]; n = math.hypot(right[0], right[1]) or 1.0; right = [c / n for c in right]
    up = [right[1] * f[2] - right[2] * f[1], right[2] * f[0] - right[0] * f[2], right[0] * f[1] - right[1] * f[0]]
    v = [point[i] - pos[i] for i in range(3)]
    z = sum(v[i] * f[i] for i in range(3))
    if z <= 1e-6: return None
    x = sum(v[i] * right[i] for i in range(3)); y = sum(v[i] * up[i] for i in range(3))
    fx = (W / 2) / math.tan(fov / 2)
    return W / 2 + fx * x / z, H / 2 - fx * y / z


started = orbit_webots.start()
say(f"Webots {started['status']} on port {started['port']} ({started.get('selected_by', 'runtime record')})")
os.environ.pop("WEBOTS_CONTROLLER_URL", None)
from orbit_mcp_server import _WebotsControllerLock
from orbit_ros.nao.humanoid import HumanoidSession
from orbit_ros.nao.mcp_server import HumanoidMcpServer
lock = _WebotsControllerLock().acquire()
s = HumanoidSession(sim="webots"); srv = HumanoidMcpServer(s, "camfree")


def call(name, args=None):
    r = srv.call_tool(name, args or {})
    return r[0] if isinstance(r, tuple) else r


def node(): return s.nao.sup.getFromDef("ORBIT_VIEW")


def view():
    n = node()
    return list(n.getField("position").getSFVec3f()), list(n.getField("orientation").getSFRotation()), n.getField("fieldOfView").getSFFloat()


def shot(label):
    r = call("capture_evidence", {"label": label, "experiment_id": os.path.basename(OUT)})
    shots[label] = (((r.get("data") or {}).get("screenshot") or {}) if isinstance(r, dict) else {}).get("screenshot")


def webots_3d_hwnd():
    import psutil, ctypes.wintypes as Wt
    u = ctypes.windll.user32
    pids = {p.pid for p in psutil.process_iter(["name"]) if (p.info["name"] or "").lower().startswith("webots")}
    found = []
    cb_t = ctypes.WINFUNCTYPE(ctypes.c_bool, Wt.HWND, Wt.LPARAM)
    def top(h, _):
        pid = Wt.DWORD(); u.GetWindowThreadProcessId(h, ctypes.byref(pid))
        if pid.value in pids and u.IsWindowVisible(h):
            def child(c, _):
                b = ctypes.create_unicode_buffer(64); u.GetClassNameW(c, b, 64)
                if "OwnDC" in b.value: found.append(c)
                return True
            u.EnumChildWindows(h, cb_t(child), 0)
        return True
    u.EnumWindows(cb_t(top), 0)
    return found[0] if found else None


try:
    # 1. tracking framing during a walk
    r = call("load_scene", {"scene": "living_room"})
    say("load_scene -> tracking:", s._vp.tracking)
    shot("cam_track_start")
    samples, cur = [], ['kitchen']
    hook = s.nao.view_hook
    def sampling_hook():
        out = hook() if hook else None
        try:
            pos, rot, fov = view()
            p, _ = s.nao.node.getPosition(), None
            px = [pixel(pos, rot, [p[0], p[1], z], fov) for z in vpm.ROBOT_SPAN_Z]
            if all(q is not None for q in px): samples.append([q[0] for q in px] + [q[1] for q in px] + [cur[0]])
        except Exception:
            pass
        return out
    s.nao.view_hook = sampling_hook
    s._vp.track_update = sampling_hook                    # keep the hook when the session re-arms tracking
    call("go_to_room", {"room": "kitchen"}); shot("cam_track_kitchen")
    cur[0] = "turn"; call("turn", {"direction": "left", "degrees": 60})
    cur[0] = "back"
    call("go_to_room", {"room": "living_room"})
    del s._vp.track_update
    if s.nao.view_hook is sampling_hook: s.nao.view_hook = s._vp.track_update
    inside = [smp for smp in samples if max(smp[0:2]) < FREE_X and min(smp[0:2]) > 0 and min(smp[2:4]) > 0 and max(smp[2:4]) < H]
    out_ = [smp for smp in samples if smp not in inside]
    edges = {"right_of_overlay_edge": sum(max(s_[0:2]) >= FREE_X for s_ in out_), "left": sum(min(s_[0:2]) <= 0 for s_ in out_),
             "top": sum(min(s_[2:4]) <= 0 for s_ in out_), "bottom": sum(max(s_[2:4]) >= H for s_ in out_)}
    say("outside samples by edge:", edges, "| first:", [[round(v) if isinstance(v, float) else v for v in s_] for s_ in out_[:8]], "| by phase:", {k: sum(s_[4] == k for s_ in out_) for k in ("kitchen", "turn", "back")},
        "| index:", [samples.index(s_) for s_ in out_[:40]])
    centres = sorted((smp[0] + smp[1]) / 2 for smp in samples)
    med = centres[len(centres) // 2] if centres else None
    check("tracking keeps the robot in view, left of the overlays", samples and len(inside) / len(samples) >= 0.95,
          samples=len(samples), share_inside=round(len(inside) / max(1, len(samples)), 4),
          median_centre_x=round(med, 1) if med else None, free_area_centre_x=FREE_X / 2,
          tracker_user_moves=s._vp.user_moves, outside_by_phase={k: sum(s_[4] == k for s_ in out_) for k in ('kitchen', 'turn', 'back')}, outside_by_edge=edges)

    # 2. free camera
    r = call("camera", {"mode": "free"}); say("camera free ->", r.get("status"), r.get("mode"))
    check("free mode switches tracking off", r.get("status") == "ok" and not s._vp.tracking and s.nao.view_hook is None)
    base, rot0, _ = view()
    t0, k, moved_by_orbit, writes = time.time(), 0, 0.0, 0
    did_walk = did_scene = False
    while time.time() - t0 < 20:
        k += 1
        user = [base[0] + 0.6 * math.sin(k / 9), base[1] + 0.4 * math.cos(k / 13), base[2] + 0.2 * math.sin(k / 7)]
        node().getField("position").setSFVec3f(user); writes += 1          # pan as a mouse drag would
        if not did_walk and time.time() - t0 > 4:
            did_walk = True; call("turn", {"direction": "right", "degrees": 40})
            moved_by_orbit = max(moved_by_orbit, math.dist(view()[0], user))
            user = view()[0]
        if not did_scene and time.time() - t0 > 10:
            did_scene = True; call("load_scene", {"scene": "living_room"})
            moved_by_orbit = max(moved_by_orbit, math.dist(view()[0], user))
            user = view()[0]
        s.nao.step(4)
        moved_by_orbit = max(moved_by_orbit, math.dist(view()[0], user))
    check("in free mode ORBIT never moves the view (pan writes, a turn and a load_scene in between)",
          moved_by_orbit < 1e-6 and not s._vp.tracking, pan_writes=writes, max_orbit_change_m=round(moved_by_orbit, 6),
          tracking_after_load_scene=s._vp.tracking)
    shot("cam_free_after_pan")

    # 3. real mouse messages to the Webots 3D window
    hwnd = webots_3d_hwnd()
    mouse = {"hwnd_found": bool(hwnd)}
    if hwnd:
        u = ctypes.windll.user32
        WM_MOUSEMOVE, WM_LBUTTONDOWN, WM_LBUTTONUP, WM_RBUTTONDOWN, WM_RBUTTONUP, WM_MOUSEWHEEL = 0x200, 0x201, 0x202, 0x204, 0x205, 0x20A
        MK_L, MK_R = 1, 2
        lp = lambda x, y: (y << 16) | (x & 0xFFFF)
        rect = (ctypes.c_long * 4)(); u.GetClientRect(hwnd, rect); cw, ch = rect[2], rect[3]
        cx, cy = cw // 2, ch // 2
        def drag(down, up, flag, dx, dy):
            before = view()[:2]
            u.PostMessageW(hwnd, WM_MOUSEMOVE, 0, lp(cx, cy)); u.PostMessageW(hwnd, down, flag, lp(cx, cy)); s.nao.step(2)
            for i in range(1, 11):
                u.PostMessageW(hwnd, WM_MOUSEMOVE, flag, lp(cx + dx * i // 10, cy + dy * i // 10)); s.nao.step(2)
            u.PostMessageW(hwnd, up, 0, lp(cx + dx, cy + dy)); s.nao.step(4)
            after = view()[:2]
            return round(math.dist(before[0], after[0]), 4), round(math.dist(vpm.view_forward(before[1]), vpm.view_forward(after[1])), 4)
        mouse["right_drag_pan"] = drag(WM_RBUTTONDOWN, WM_RBUTTONUP, MK_R, 120, 60)
        mouse["left_drag_rotate"] = drag(WM_LBUTTONDOWN, WM_LBUTTONUP, MK_L, 150, 0)
        before = view()[0]
        pt = (ctypes.c_long * 2)(cx, cy); u.ClientToScreen(hwnd, pt)
        for _ in range(3):
            u.PostMessageW(hwnd, WM_MOUSEWHEEL, (120 << 16), lp(pt[0], pt[1])); s.nao.step(3)
        mouse["wheel_zoom_m"] = round(math.dist(before, view()[0]), 4)
        mouse["client_size"] = [cw, ch]
        say("posted mouse input ->", mouse)
        moved = any(v[0] > 1e-3 or v[1] > 1e-3 for v in (mouse["right_drag_pan"], mouse["left_drag_rotate"])) or mouse["wheel_zoom_m"] > 1e-3
        mouse["webots_reacted"] = moved
        mouse["tracking_after"] = s._vp.tracking
    checks.append({"check": "real mouse messages to the Webots window (informational)", "passed": None, **mouse})
    shot("cam_free_after_mouse")

    # 4. back to tracking
    r = call("camera", {"mode": "follow"}); s.nao.step(60)
    check("camera follow takes the view again", r.get("status") == "ok" and s._vp.tracking and not s._vp.free_mode)
    shot("cam_follow_again")
finally:
    passed = sum(1 for c in checks if c["passed"] is True); total = sum(1 for c in checks if c["passed"] is not None)
    json.dump({"port": started["port"], "checks": checks, "passed": passed, "total": total, "screenshots": shots, "log": log},
              open(os.path.join(OUT, "summary.json"), "w"), indent=1, default=str)
    lock.release()
    stopped = orbit_webots.stop() if started["status"] == "started" else {"status": "left running"}
    say(f"RESULT: {passed}/{total} checks passed | Webots {stopped.get('status')}, port free: {stopped.get('port_free')} | {OUT}")
