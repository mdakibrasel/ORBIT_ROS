"""Live integration test of the controller port: real Webots, NAO extern controller, MCP server and MCP client.

    python tools/live/port_isolation_live.py [--collision-port 1237] [--second-port 21300]

Run it with no other ORBIT Webots running (it starts and stops the project's managed Webots itself). Steps:
  0. the machine's dynamic (ephemeral) port range and excluded ranges; the risk of 1235, 1236 and 21235; 21235 free;
  1. root cause, reproduced: another program listens on the port (the operating system hands ports of its dynamic range
     to any program that opens a listener without naming a port; on this machine 1024-15000, so 1235 too), and Webots is
     started on it directly: Webots listens on the next port and says nothing, so a launcher waiting on the requested
     port connects to the other program or waits forever (tools/live/port_collision_live.py has all occupation cases);
  2. the fixed launcher in the same race (orbit_webots.start told to use the taken port): it sees that Webots moved,
     stops that Webots, starts again on a free port and records the port Webots really listens on;
  3. default start (no WEBOTS_CONTROLLER_URL, no ORBIT_WEBOTS_PORT): Webots on 21235, recorded in .orbit_runtime.json;
  4. an MCP client starts the MCP server with no port setting: the server finds 21235 through the runtime record, the NAO
     extern controller connects (connection_status, get_pose) and the robot walks (go_to_room kitchen);
  5. a second Webots on another port with its own MCP server: each server keeps its own port and lock; a duplicate
     server on 21235 is refused by the lock; closing the second Webots does not disturb the first;
  6. restart and reconnection: the default Webots is stopped and started again (same port 21235) and a new MCP server
     connects and moves the robot;
  7. everything is shut down: ports free, no Webots or server process of this test left, lock files released, no
     runtime record left.
Output: results_experiments/port_isolation_<stamp>/summary.json and log.txt
"""
import argparse, json, os, socket, subprocess, sys, time
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT); os.chdir(ROOT)
import psutil
import orbit_webots
from orbit_ros import ports
from orbit_chat import McpConnection, DEFAULT_SERVER_ARGS

ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
ap.add_argument("--collision-port", type=int, default=1237, help="a port inside the dynamic range, for steps 1-2")
ap.add_argument("--second-port", type=int, default=21300)
a = ap.parse_args()
PD, PX = ports.DEFAULT_PORT, a.collision_port
OUT = os.path.join(ROOT, "results_experiments", "port_isolation_" + time.strftime("%Y%m%dT%H%M%SZ", time.gmtime()))
os.makedirs(OUT, exist_ok=True)
checks, log = {}, []


def say(*x):
    line = time.strftime("%H:%M:%S ") + " ".join(str(v) for v in x); print(line, flush=True); log.append(line)


def note(k, ok, detail=""):
    checks[k] = {"ok": bool(ok), "detail": detail}; say(("PASS " if ok else "FAIL ") + k, str(detail)[:300])


def tree(pid):
    try: return [pid] + [c.pid for c in psutil.Process(pid).children(recursive=True)]
    except psutil.NoSuchProcess: return []


def kill(pid):
    procs = []
    for q in tree(pid):
        try: procs.append(psutil.Process(q))
        except psutil.NoSuchProcess: pass
    for q in procs:
        try: q.kill()
        except psutil.NoSuchProcess: pass
    psutil.wait_procs(procs, timeout=15)


def take_port_with_a_listener(port):
    """Occupy `port` like another program's server that got it from the dynamic range: a socket listening on it."""
    s = socket.socket(); s.bind(("0.0.0.0", port)); s.listen(4)
    return [s]


SERVERS = []


def server(url=None):
    env = os.environ
    env.pop("WEBOTS_CONTROLLER_URL", None); env.pop("ORBIT_WEBOTS_PORT", None); env["ORBIT_HOME_DOCK"] = "0"
    if url: env["WEBOTS_CONTROLLER_URL"] = url
    m = McpConnection(DEFAULT_SERVER_ARGS); SERVERS.append(m)
    return m


def call(m, name, args=None, timeout=600):
    """One MCP tool call; a server that does not answer within `timeout` s is a failure (and is killed), never a hang."""
    import threading
    box = {}
    th = threading.Thread(target=lambda: box.update(txt=m.call(name, args or {})), daemon=True); th.start(); th.join(timeout)
    if th.is_alive():
        kill(m.c.p.pid)
        return {"status": "timeout", "message": f"{name}: no answer within {timeout} s"}
    if "txt" not in box:
        return {"status": "error", "message": "server closed"}
    try: return json.loads(box["txt"])
    except ValueError: return {"raw": box["txt"][:300]}


def pose_of(r):
    d = r.get("data") if isinstance(r.get("data"), dict) else r
    return d if isinstance(d, dict) and "x" in d else None


def close(m):
    try: m.close()
    except Exception: pass


def our_servers():
    return [p.pid for p in psutil.process_iter(["cmdline", "ppid"])
            if p.info["ppid"] == os.getpid() and "orbit_mcp_server.py" in " ".join(p.info["cmdline"] or [])]


extra = []
try:
    # 0. environment ---------------------------------------------------------------------------------------------
    rng, exc = ports.dynamic_range(), ports.excluded_ranges()
    say("dynamic range", rng, "excluded", exc)
    risks = {p: ports.port_risk(p) for p in (1235, 1236, PX, PD, a.second_port)}
    note("risk_table", risks[PD] is None and risks[a.second_port] is None, risks)
    note("default_port_is_21235", PD == 21235 and ports.default_port() == 21235 or bool(os.environ.get("ORBIT_WEBOTS_PORT")),
         ports.default_port())
    rec = ports.read_runtime()
    note("no_orbit_webots_running_before", not (rec and orbit_webots.ours(rec.get("pid")) and ports.listening(rec["port"])), rec)
    note("port_21235_free_before", ports.is_free(PD))

    # 1. root cause reproduced -------------------------------------------------------------------------------------
    held = take_port_with_a_listener(PX)
    note("collision_port_held_by_another_listener", ports.listening(PX) and not ports.is_free(PX), PX)
    exe = orbit_webots.find_webots()
    raw = subprocess.Popen([exe, "--mode=fast", "--minimize", "--batch", f"--port={PX}", orbit_webots.WORLD],
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    t0, got = time.time(), []
    while not got and time.time() - t0 < 90:
        got = [p for p in ports.listening_ports(tree(raw.pid)) if PX <= p <= PX + 64]
        if not got: time.sleep(0.5)
    note("raw_webots_moved_silently", bool(got) and PX not in got,
         f"asked for --port={PX}, Webots listens on {got}; {PX} is still the other program's port")
    kill(raw.pid)

    # 2. fixed launcher in the same race ---------------------------------------------------------------------------
    real_choose = ports.choose_port
    ports.choose_port = lambda pref=None, *k, **kw: PX if pref == PX else real_choose(pref, *k, **kw)   # check passed, then taken
    try:
        info = orbit_webots.start(port=PX, mode="fast", minimize=True)
    finally:
        ports.choose_port = real_choose
    rec = ports.read_runtime() or {}
    cmd = " ".join(psutil.Process(rec["pid"]).cmdline()) if rec.get("pid") and psutil.pid_exists(rec["pid"]) else ""
    note("launcher_detects_move_and_records_real_port",
         info["port"] != PX and ports.listening(info["port"]) and rec.get("port") == info["port"]
         and f"--port={info['port']}" in cmd and "taken at start" in info.get("selected_by", ""),
         {"info": info, "record": rec, "cmdline_port_matches": f"--port={info['port']}" in cmd})
    st = orbit_webots.stop()
    note("launcher_stop_frees_port", st.get("port_free"), st)
    for s in held: s.close()

    # 3. default start ---------------------------------------------------------------------------------------------
    for k in ("WEBOTS_CONTROLLER_URL", "ORBIT_WEBOTS_PORT"): os.environ.pop(k, None)
    t0 = time.time(); info = orbit_webots.start(minimize=True); dt = time.time() - t0
    rec = ports.read_runtime() or {}
    note("default_start_on_21235", info["port"] == PD and rec.get("port") == PD and ports.listening(PD),
         f"{info} in {dt:.1f} s")
    note("endpoint_resolves_to_21235", ports.endpoint()[1] == PD, ports.resolve())

    # 4. MCP client -> server -> NAO, no port setting --------------------------------------------------------------
    A = server()
    st = call(A, "connection_status"); p0 = pose_of(call(A, "get_pose"))
    note("mcp_server_found_21235", st.get("controller_port") == PD and st.get("connected"),
         {k: st.get(k) for k in ("controller_url", "controller_port", "connected", "backend")})
    note("nao_get_pose", p0 is not None, p0)
    note("lock_file_21235", os.path.exists(os.path.join(ROOT, f".orbit_nao_webots_{PD}.lock")))
    r = call(A, "go_to_room", {"room": "kitchen"}); p1 = pose_of(call(A, "get_pose"))
    note("nao_walks_to_kitchen", r.get("status") == "ok" and p1 and p1.get("room") == "kitchen" and not p1.get("fallen"),
         f"{r.get('status')} {r.get('message', '')[:120]} pose={p1}")

    # 5. second instance, isolation --------------------------------------------------------------------------------
    PB = ports.choose_port(a.second_port)
    rawB = subprocess.Popen([exe, "--mode=fast", "--minimize", "--batch", f"--port={PB}", orbit_webots.WORLD],
                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    extra.append(rawB.pid)
    t0 = time.time()
    while not ports.listening(PB) and time.time() - t0 < 90: time.sleep(0.5)
    note("second_webots_started", PB in ports.listening_ports(tree(rawB.pid)), PB)
    B = server(ports.url_for(PB))
    stB = call(B, "connection_status")
    note("second_server_own_port", stB.get("controller_port") == PB and pose_of(call(B, "get_pose")) is not None,
         {k: stB.get(k) for k in ("controller_url", "controller_port")})
    os.environ.pop("WEBOTS_CONTROLLER_URL", None)
    dup = subprocess.run([sys.executable, os.path.join(ROOT, "orbit_mcp_server.py")] + DEFAULT_SERVER_ARGS,
                         env=dict(os.environ, ORBIT_HOME_DOCK="0"), input=b"", capture_output=True, timeout=120, cwd=ROOT)
    msg = (dup.stderr + dup.stdout).decode(errors="replace")
    note("duplicate_server_on_21235_refused", "already running" in msg and f"port {PD}" in msg and dup.returncode != 0,
         f"exit {dup.returncode}: " + next((l for l in msg.splitlines() if "already running" in l), msg[-200:]))
    kill(rawB.pid)
    time.sleep(2)
    stB = call(B, "connection_status", timeout=60) if B.c.p.poll() is None else {"server_exited": B.c.p.returncode}
    note("second_server_noticed_loss", stB.get("recovery_required") is True and stB.get("connected") is False,
         json.dumps({k: stB.get(k) for k in ("status", "connected", "connection_state", "recovery_required", "detail")})[:300])
    close(B)
    stA = call(A, "connection_status"); pA = pose_of(call(A, "get_pose"))
    note("default_server_unaffected", not stA.get("recovery_required") and pA is not None, pA)
    close(A); time.sleep(2)

    # 6. restart and reconnection ----------------------------------------------------------------------------------
    st = orbit_webots.stop()
    note("default_webots_stopped", st.get("status") == "stopped" and st.get("port_free"), st)
    info = orbit_webots.start(minimize=True)
    note("default_webots_restarted_same_port", info["port"] == PD and ports.listening(PD), info)
    A2 = server()
    st = call(A2, "connection_status"); r = call(A2, "go_to_room", {"room": "living_room"}); p2 = pose_of(call(A2, "get_pose"))
    note("reconnected_and_walks", st.get("controller_port") == PD and r.get("status") == "ok" and p2 and not p2.get("fallen"),
         f"{r.get('status')} pose={p2}")
    close(A2); time.sleep(2)
finally:
    # 7. shut down -------------------------------------------------------------------------------------------------
    for m in SERVERS:
        close(m)
        if m.c.p.poll() is None: kill(m.c.p.pid)
    for pid in extra:
        if psutil.pid_exists(pid): kill(pid)
    st = orbit_webots.stop()
    time.sleep(2)
    note("port_21235_free_after", not ports.listening(PD), st)
    left = [p.pid for p in psutil.process_iter(["name", "cmdline"]) if (p.info["name"] or "").lower().startswith("webots")
            and orbit_webots.WORLD.lower() in " ".join(p.info["cmdline"] or []).lower()]
    note("no_project_webots_left", not left, left)
    note("no_server_processes_left", not our_servers(), our_servers())
    note("no_runtime_record_left", ports.read_runtime() is None)
    import msvcrt
    for p in (PD,):
        path = os.path.join(ROOT, f".orbit_nao_webots_{p}.lock")
        if not os.path.exists(path): continue
        f = open(path, "r+b"); f.seek(0)
        try: msvcrt.locking(f.fileno(), msvcrt.LK_NBLCK, 1); f.seek(0); msvcrt.locking(f.fileno(), msvcrt.LK_UNLCK, 1); free = True
        except OSError: free = False
        f.close(); note(f"lock_{p}_released", free)
    summary = {"default_port": PD, "collision_port": PX, "dynamic_range": ports.dynamic_range(),
               "excluded_ranges": ports.excluded_ranges(), "checks": checks,
               "passed": sum(c["ok"] for c in checks.values()), "total": len(checks),
               "all_pass": all(c["ok"] for c in checks.values())}
    json.dump(summary, open(os.path.join(OUT, "summary.json"), "w"), indent=1, default=str)
    open(os.path.join(OUT, "log.txt"), "w", encoding="utf-8").write("\n".join(log) + "\n")
    say(f"RESULT {summary['passed']}/{summary['total']}", "ALL PASS" if summary["all_pass"] else "SOME FAILED", OUT)
