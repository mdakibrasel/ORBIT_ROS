"""Live check of the home dock service and its lights (fix log #54), in the normal configuration (dock service on).

    python tools/live/dock_idle_live.py [--wait 8]

Webots is started on a port chosen by orbit_ros.ports (the default, or the next free one) with ORBIT_STATION_LOG, so the
station controller writes the phase it displays and its simulated time once per simulated second. The port is recorded
in .orbit_runtime.json and the MCP server is started WITHOUT a controller URL, so it has to discover it as in normal use.
The MCP server (home dock on) is driven through stdio:
  1. attached: --attach-existing, no command yet except the read-only dock_status;
  2. after load_scene + stop_robot (stop latch set);
  3. after load_scene (latch cleared);
  4. charging-state flow: walk off the station, then wait without commands until the dock walks the robot back and
     charges it again, then until the battery is full; every displayed phase change is recorded with its time, and
     screenshots are taken in each state.
In phases 1-3 the test waits without commands and measures how far simulated time (station heartbeat) and the battery
moved. Output: results_experiments/dock_idle_<stamp>/summary.json, station_heartbeat.log, server_stderr.log, screenshots.
"""
import argparse, json, os, re, subprocess, sys, time
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT)
from orbit_ros import ports
import orbit_webots

ap = argparse.ArgumentParser(); ap.add_argument("--wait", type=float, default=8.0); ap.add_argument("--return-timeout", type=float, default=150.0)
ap.add_argument("--full-timeout", type=float, default=300.0)
a = ap.parse_args()
out = os.path.join(ROOT, "results_experiments", "dock_idle_" + time.strftime("%Y%m%dT%H%M%SZ", time.gmtime()))
os.makedirs(out, exist_ok=True)
hb = os.path.join(out, "station_heartbeat.log")
# the server must find the port itself: no inherited controller URL
for k in ("WEBOTS_CONTROLLER_URL", "ORBIT_PORT_METHOD"):
    os.environ.pop(k, None)
os.environ["ORBIT_HOME_DOCK"] = "1"
sys.stderr = open(os.path.join(out, "server_stderr.log"), "w", encoding="utf-8", buffering=1)   # the MCP server's stderr


def say(*parts):
    print(time.strftime("%H:%M:%S"), *parts, flush=True)


def sim_t():
    try: ts = re.findall(r"t=([0-9.]+)", open(hb).read())
    except OSError: return None
    return float(ts[-1]) if ts else None


def phase():
    try: return re.findall(r"phase=(\S*)", open(hb).read())[-1]
    except (OSError, IndexError): return None


exe = orbit_webots.find_webots()
assert exe, "Webots not found"
port = ports.choose_port()
how = "default" if port == ports.default_port() else f"fallback: {ports.default_port()} was busy"
env = dict(os.environ, ORBIT_STATION_LOG=hb)
wb = subprocess.Popen([exe, "--mode=realtime", "--minimize", "--batch", "--stdout", "--stderr", f"--port={port}", orbit_webots.WORLD],
                      env=env, stdout=open(os.path.join(out, "webots.log"), "w"), stderr=subprocess.STDOUT)
t0 = time.time()
while not ports.listening(port) and time.time() - t0 < 90: time.sleep(1)
assert ports.listening(port), "Webots did not open its port"
ports.write_runtime(port, pid=orbit_webots._listener_pid(port) or wb.pid, world=orbit_webots.WORLD, selected_by=how)
say(f"Webots pid {wb.pid} listening on 127.0.0.1:{port} (selected by: {how}); runtime record written")
time.sleep(3)

from orbit_chat import McpConnection
m = McpConnection(["--robot", "nao", "--sim", "webots", "--attach-existing"])
say(f"MCP connected: {m.server_info['name']} {m.server_info['version']}, {len(m.tools)} tools")
results, calls = {}, []


def jcall(name, args=None):
    t = time.time()
    try: r = json.loads(m.call(name, args or {}))
    except ValueError: r = {}
    calls.append({"tool": name, "args": args or {}, "status": r.get("status"), "s": round(time.time() - t, 2)})
    return r


def measure(tag):
    s0, b0 = sim_t(), jcall("dock_status").get("data", {}).get("battery_pct")
    w0 = time.time(); time.sleep(a.wait)
    s1, ds = sim_t(), jcall("dock_status").get("data", {})
    adv = None if s0 is None or s1 is None else round(s1 - s0, 1)
    results[tag] = {"wall_s": round(time.time() - w0, 1), "sim_advanced_s": adv, "station_phase": phase(),
                    "battery_before": b0, "battery_after": ds.get("battery_pct"),
                    "dock": {k: ds.get(k) for k in ("state", "docked", "error")},
                    "animating": adv is not None and adv > 0.25 * a.wait}
    r = results[tag]
    say(f"{tag}: sim time +{r['sim_advanced_s']} s in {r['wall_s']} s wall, station shows '{r['station_phase']}', "
        f"battery {r['battery_before']} -> {r['battery_after']}, animating={r['animating']}")


def shot(label):
    r = jcall("capture_evidence", {"label": label, "experiment_id": os.path.basename(out)})
    shot_info = ((r.get("data") or {}).get("screenshot") or {})
    return shot_info.get("screenshot") or shot_info.get("message")


jcall("dock_status"); measure("1_attached_no_scene_latched")
jcall("load_scene", {"scene": "living_room"}); jcall("stop_robot"); measure("2_stop_latch")
jcall("load_scene", {"scene": "living_room"}); measure("3_normal")

# 4: charging-state flow
jcall("camera", {"mode": "closeup"})
flow, shots = [], {"on_dock_charging": shot("dock_charging")}
last = None


def track(until, timeout):
    global last
    t_end = time.time() + timeout
    while time.time() < t_end:
        p = phase()
        if p != last:
            ds = jcall("dock_status").get("data", {})
            flow.append({"wall": time.strftime("%H:%M:%S"), "sim_t": sim_t(), "station_phase": p,
                         "dock_state": ds.get("state"), "docked": ds.get("docked"), "battery_pct": ds.get("battery_pct")})
            say(f"  station phase -> {p} (dock state {ds.get('state')}, docked {ds.get('docked')}, battery {ds.get('battery_pct')})")
            last = p
        if until(p): return True
        time.sleep(0.5)
    return False


track(lambda p: True, 1)
r = jcall("walk_forward", {"steps": 2})
say(f"walk_forward 2 -> {r.get('status')}")
track(lambda p: p in ("standby", "task_done", "deployed"), 20)
shots["off_dock"] = shot("dock_robot_away")
returned = track(lambda p: p in ("charging", "full") and any(f["station_phase"] == "returning" for f in flow), a.return_timeout)
time.sleep(3)
shots["back_on_dock"] = shot("dock_back_charging")
full = track(lambda p: p == "full", a.full_timeout) if returned else False
if full:
    time.sleep(4)                                       # the green completion pulse runs 2.5 s after the change
    shots["full"] = shot("dock_full")
final = jcall("dock_status").get("data", {})
say(f"returned and charging again: {returned}; full: {full}; final dock state {final.get('state')}, docked {final.get('docked')}, battery {final.get('battery_pct')}")

m.close(); time.sleep(2)
subprocess.run(["taskkill", "/PID", str(wb.pid), "/T", "/F"], capture_output=True)   # the Webots this test started
ports.clear_runtime(port)
time.sleep(3)
summary = {"port": port, "port_selected_by": how, "phases": results, "all_animating": all(r["animating"] for r in results.values()),
           "charging_flow": flow, "returned_and_charging": returned, "reached_full": full, "final_dock": final, "screenshots": shots,
           "tool_calls": calls, "tool_errors": [c for c in calls if c["status"] == "error"],
           "port_free_after": not ports.listening(port)}
json.dump(summary, open(os.path.join(out, "summary.json"), "w"), indent=1, default=str)
say("RESULT:", "ALL ANIMATING" if summary["all_animating"] else "FROZEN IN SOME PHASE", "|",
    "charging flow complete" if returned else "robot did NOT return and charge within the timeout", "|",
    "full reached" if full else "full NOT reached", "|",
    f"{len(summary['tool_errors'])} tool errors in {len(calls)} calls", "| port free after:", summary["port_free_after"], "|", out)
