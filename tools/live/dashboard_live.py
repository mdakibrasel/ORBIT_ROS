"""Live test of the home-station dashboard (orbit_station.c + home_dock.HomeDock) in the running ORBIT Webots.

    python tools/live/dashboard_live.py                 # both parts, the second in a fresh process
    python tools/live/dashboard_live.py --part main     # (internal) the session part
    python tools/live/dashboard_live.py --part fault --out DIR   # (internal) the link-fault part

Part "main" (one session with the home dock and the real MCP tool list, as orbit_mcp_server.py runs it):
  charging   the robot walks onto the station (go_to_station) and charges: overview with battery, tools, regression
  command    go_to_room kitchen, photographed during the walk from the command's own progress callback (executing)
  success    the result screen after that command (its real status, message, duration and the tests naming it)
  failure    a command the session rejects (go_to_object with an object the house does not have): its real result
  standby    after the result has been shown, the robot is off the station: standby overview
  The process then ends WITHOUT closing the dock (os._exit), as a crashed or killed MCP server would.
Part "fault" (a new process that attaches as the robot controller but does not run the dock service):
  link_fault simulated time runs on while nobody publishes the station state: "dock service not responding"
  recovered  the dock service starts again: the overview returns
  closed     the dock service stops normally: "session closed" (not a fault)
For every state the script reads the customData the station got and photographs the monitor straight on (monitor_<state>.png)
and in context with the dock and the robot (context_<state>.png). Output: results_experiments/dashboard_<stamp>/summary.json
"""
import argparse, json, math, os, subprocess, sys, threading, time
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT); os.chdir(ROOT)
sys.path.insert(0, os.path.join(ROOT, "tools", "live"))

ap = argparse.ArgumentParser(); ap.add_argument("--part", default="all"); ap.add_argument("--out", default=None)
a = ap.parse_args()
OUT = a.out or os.path.join(ROOT, "results_experiments", "dashboard_" + time.strftime("%Y%m%dT%H%M%SZ", time.gmtime()))
os.makedirs(OUT, exist_ok=True)

if a.part == "all":
    env = dict(os.environ, PYTHONIOENCODING="utf-8")
    r1 = subprocess.call([sys.executable, "-u", __file__, "--part", "main", "--out", OUT], env=env)
    time.sleep(3.0)                                             # Webots runs on alone: the heartbeat stops
    r2 = subprocess.call([sys.executable, "-u", __file__, "--part", "fault", "--out", OUT], env=env)
    parts = {}
    for p in ("main", "fault"):
        f = os.path.join(OUT, f"summary_{p}.json")
        parts[p] = json.load(open(f)) if os.path.exists(f) else {"missing": True}
    checks = {**parts["main"].get("checks", {}), **parts["fault"].get("checks", {})}
    json.dump({"exit_codes": [r1, r2], "checks": checks, "passed": sum(checks.values()), "total": len(checks), **parts},
              open(os.path.join(OUT, "summary.json"), "w"), indent=1)
    print(f"{sum(checks.values())}/{len(checks)} checks passed\nOUT {OUT}")
    sys.exit(0 if checks and all(checks.values()) and r2 == 0 else 1)

from lighting_live import rot_matrix, axis_angle
from orbit_ros.nao.humanoid import HumanoidSession
from orbit_ros.nao import house
from orbit_ros.nao.screenshot import capture_supervisor

s = HumanoidSession(sim="webots", log_dir=False, memory=False)
nao = s.nao; sup = nao.sup
if getattr(s, "_vp", None) is not None: s._vp.hold()
vp = sup.getFromDef("ORBIT_VIEW")
pos_f, rot_f, fov_f = vp.getField("position"), vp.getField("orientation"), vp.getField("fieldOfView")
station = sup.getFromDef("ORBIT_STATION").getField("customData")
mon = sup.getFromDef("ORBIT_STATION").getPosition()                  # monitor centre (the Robot node's origin)
R = {"states": {}, "checks": {}}


def look(c, tgt, fov):
    yaw = math.degrees(math.atan2(tgt[1] - c[1], tgt[0] - c[0]))
    pitch = math.degrees(math.atan2(c[2] - tgt[2], math.hypot(tgt[0] - c[0], tgt[1] - c[1])))
    pos_f.setSFVec3f(list(c)); rot_f.setSFRotation(axis_angle(rot_matrix(yaw, pitch))); fov_f.setSFFloat(fov)


def shoot(name, settle_steps=40):
    """Photograph the monitor straight on and the station in context; record the state the station was given."""
    nao.step(settle_steps)                                           # the station redraws every 0.1 s of simulated time
    look((mon[0] - 1.25, mon[1], mon[2] + 0.05), (mon[0], mon[1], mon[2] + 0.05), 0.9)
    nao.step(3); capture_supervisor(sup, os.path.join(OUT, f"monitor_{name}.png"))
    look((mon[0] - 2.6, mon[1] - 1.0, 1.45), (mon[0] - 0.3, mon[1], 0.66), 1.1)
    nao.step(3); capture_supervisor(sup, os.path.join(OUT, f"context_{name}.png"))
    value = station.getSFString()
    R["states"][name] = {"customData": value, "sim_t": round(sup.getTime(), 2)}
    print(f"[{name}] {value[:160]}", flush=True)
    return value


def fields(v):
    p = v.split("|"); return p[:5], dict(x.split("=", 1) for x in p[5:] if "=" in x)


try:
    if a.part == "main":
        from orbit_ros.nao.mcp_server import HumanoidMcpServer
        HumanoidMcpServer(s, "dashboard-live")                       # sets s.mcp_tool_names from the real tools/list
        s.load_scene("living_room")
        d = s.enable_home_dock(idle_return_s=600, start_level=58.0)
        r = s.robot_call("go_to_station", {})
        R["go_to_station"] = {"status": r["status"], "message": r.get("message")}
        x, y, z = nao.node.getPosition()                            # robot origin standing on the new dock
        R["docked_origin"] = {"x": round(x, 4), "y": round(y, 4), "z": round(z, 4),
                              "park": list(house.HOME_STATION["park"]), "upright_R22": round(nao.node.getOrientation()[8], 4)}
        t_end = time.time() + 6
        while time.time() < t_end: time.sleep(0.2)                   # the dock's idle loop steps and charges
        with d.lock:
            v = shoot("charging")
        c, kv = fields(v)
        R["checks"]["charging_phase"] = c[0] in ("charging", "full")
        R["checks"]["tools_listed"] = int(kv.get("nt", 0)) == len(s.mcp_tool_names) and "go_to_room" in kv.get("tl", "")
        R["checks"]["regression_reported"] = bool(kv.get("reg"))
        R["checks"]["heartbeat"] = "hb" in kv

        shots = {"n": 0}
        def progress(info):                                          # runs in the command, between motions
            shots["n"] += 1
            if shots["n"] == 4:
                d.on_step()                                          # publish this moment's progress first
                v = shoot("command", settle_steps=4)
                c, kv = fields(v)
                R["checks"]["command_phase"] = c[0] in ("deployed", "task_received") and c[3] == "go_to_room"
                R["checks"]["command_args"] = kv.get("args") == "room=kitchen"
                R["checks"]["command_progress_measured"] = "prog" in kv and "kitchen" in kv.get("pl", "")
        s._task_progress_callback = progress
        r = s.robot_call("go_to_room", {"room": "kitchen"})
        s._task_progress_callback = None
        R["go_to_room"] = {"status": r["status"], "message": r.get("message")}
        with d.lock:
            v = shoot("success")
        c, kv = fields(v)
        R["checks"]["result_phase"] = c[0] == "task_done" and c[4] == r["status"]
        R["checks"]["result_message_is_the_tools"] = kv.get("rmsg", "") == "".join(
            ch if 32 <= ord(ch) < 127 and ch != "|" else ("/" if ch == "|" else " ") for ch in str(r.get("message", ""))).strip()[:120]
        R["checks"]["result_regression_for_tool"] = kv.get("regtool", "").startswith(("go_to_room:", "no test names"))

        r = s.robot_call("go_to_object", {"name": "piano"})
        R["go_to_object_piano"] = {"status": r["status"], "message": r.get("message")}
        with d.lock:
            v = shoot("failure")
        c, kv = fields(v)
        R["checks"]["failure_shown_as_returned"] = c[0] == "task_done" and c[4] == r["status"] and r["status"] != "ok"

        t_sim = sup.getTime(); t_end = time.time() + 60             # the controller leaves the result after 15 s
        while time.time() < t_end and sup.getTime() - t_sim < 17: time.sleep(0.5)
        with d.lock:
            v = shoot("standby")
        c, kv = fields(v)
        # the dock keeps "task_done" until the robot docks again; the monitor shows the overview after 15 s (photo)
        R["checks"]["standby_after_result"] = c[0] in ("standby", "task_done") and kv.get("last", "").startswith("go_to_object")
        json.dump(R, open(os.path.join(OUT, "summary_main.json"), "w"), indent=1)
        print("main part done: ending the process without closing the dock (simulated crash)", flush=True)
        sys.stdout.flush(); os._exit(0)

    else:                                                            # fault part: attached, no dock service running
        before = station.getSFString()
        t0 = sup.getTime()
        while sup.getTime() - t0 < 8.0: nao.step(5)
        v = shoot("link_fault")
        R["checks"]["link_fault_state_unchanged"] = v == before      # nobody published: the station must detect it
        d = s.enable_home_dock(idle_return_s=600, start_level=50.0)
        time.sleep(4.0)
        with d.lock:
            v = shoot("recovered")
        R["checks"]["recovered_publishes"] = v != before and "hb=" in v and not v.startswith("closed")
        d.stop()
        v = shoot("closed")
        R["checks"]["closed_phase"] = v.startswith("closed|")
        json.dump(R, open(os.path.join(OUT, "summary_fault.json"), "w"), indent=1)
finally:
    if getattr(s, "_vp", None) is not None: s._vp.release()
