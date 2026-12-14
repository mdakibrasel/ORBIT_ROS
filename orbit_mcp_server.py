r"""ORBIT ROS MCP server: control the NAO humanoid in the Webots house in natural language from an AI client.

The AI client (Claude Desktop, VS Code agent mode, Gemini CLI, orbit_chat.py, ...) starts this script itself over stdio; you only
put its path in the client's configuration (python orbit_mcp_server.py --print-config prints it).

    python orbit_mcp_server.py --robot nao --sim webots --keep-alive   # live Webots house (open it first: START_STOP_ORBIT.ps1 or orbit_webots.py start)
    python orbit_mcp_server.py --sim fake                              # in-process stand-in, no Webots (tests, offline checks)
    python orbit_mcp_server.py --selftest [--sim fake]                 # start the server as a client would and run a short scripted session
    python orbit_mcp_server.py --health-check                          # is the Webots controller endpoint up?

The Webots controller endpoint is found by orbit_ros.ports (WEBOTS_CONTROLLER_URL, the launcher's .orbit_runtime.json, or the
default). stdout carries the MCP protocol and nothing else; diagnostics go to stderr and to logs/, and every robot call is written
to results_mcp/nao_session_*.jsonl.
"""
from __future__ import annotations
import argparse, json, os, sys, time
ROOT = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, ROOT)


def _controller_endpoint():
    """(host, port, url) of the Webots controller endpoint (orbit_ros.ports)."""
    from orbit_ros import ports
    return ports.endpoint()


def _lock_path(port):
    """One controller lock per Webots instance (port)."""
    return os.path.join(ROOT, f".orbit_nao_webots_{int(port)}.lock")


class _WebotsControllerLock:
    """Keep one live NAO/Webots MCP controller per Webots controller endpoint (host:port) of this project checkout."""
    def __init__(self, port=None):
        self._file = None
        self.port = _controller_endpoint()[1] if port is None else port

    def acquire(self):
        self._file = open(_lock_path(self.port), "a+", encoding="ascii")
        try:
            if os.name == "nt":
                import msvcrt
                self._file.seek(0)
                msvcrt.locking(self._file.fileno(), msvcrt.LK_NBLCK, 1)
            else:
                import fcntl
                fcntl.flock(self._file.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except (OSError, IOError):
            self._file.close()
            self._file = None
            raise RuntimeError(
                f"another orbit_nao MCP controller is already running for this project on controller port {self.port}; "
                "stop it first, or start another Webots instance"
            ) from None
        self._file.seek(0)
        self._file.truncate()
        self._file.write(f"{os.getpid()}\n")
        self._file.flush()
        return self

    def release(self):
        if self._file is None:
            return
        try:
            if os.name == "nt":
                import msvcrt
                self._file.seek(0)
                msvcrt.locking(self._file.fileno(), msvcrt.LK_UNLCK, 1)
            else:
                import fcntl
                fcntl.flock(self._file.fileno(), fcntl.LOCK_UN)
        finally:
            self._file.close()
            self._file = None

def _version():
    try: return open(os.path.join(ROOT, "VERSION"), encoding="utf-8").read().strip()
    except OSError: return "0"

def build_parser():
    from orbit_ros.nao.sim_select import SIMS
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--robot", choices=("nao",), default="nao", help="the NAO humanoid (the only robot)")
    ap.add_argument("--sim", choices=SIMS, default="webots", help="webots (default: the live house) or fake (in-process stand-in)")
    ap.add_argument("--scene", default="living_room", help="room the robot starts in: living_room | kitchen | bedroom | bathroom")
    ap.add_argument("--max-calls", type=int, default=500, help="robot calls allowed per scene (runaway protection)")
    ap.add_argument("--log-dir", default=None, help="audit log folder (default results_mcp/)")
    ap.add_argument("--no-memory", action="store_true", help="NAO: do not store or recall past observations, positions, obstacles and actions")
    ap.add_argument("--memory-db", default=None, help="NAO: SQLite memory file (default results_mcp/nao_memory.db)")
    ap.add_argument("--no-memory-retrieval", action="store_true", help="NAO: keep memory but do not RETRIEVE past episodes/strategies (writes only)")
    ap.add_argument("--no-memory-write", action="store_true", help="NAO: keep memory retrieval but do not WRITE new episodes/strategies after a task")
    ap.add_argument("--memory-max-records", type=int, default=5000, help="NAO: cap on rows per memory table (oldest dropped beyond this)")
    ap.add_argument("--keep-alive", action="store_true", help="NAO + Webots: stay connected (Webots keeps running) after the client or self-test ends")
    ap.add_argument("--attach-existing", action="store_true",
                    help="NAO + Webots recovery: attach at the current pose and lock motion until load_scene is explicitly called")
    ap.add_argument("--selftest", action="store_true", help="start the server as the AI client would and run a short scripted session")
    ap.add_argument("--print-config", action="store_true", help="print the Claude Desktop / Gemini CLI configuration block for THIS folder and "
                    "THIS Python (run it with the .venv Python), then exit")
    ap.add_argument("--health-check", action="store_true", help="quick, non-connecting readiness probe: is the Webots "
                    "controller endpoint listening? Does not take the controller slot; exit 0 = ready, 2 = not ready.")
    ap.add_argument("--verify-robot", action="store_true", help="with --health-check, take the controller slot briefly and read the NAO pose; "
                    "use only before starting the MCP server")
    return ap

def print_config(a, argv):
    """The mcpServers block with this Python and this folder, correctly escaped, ready to paste into the client's JSON file."""
    extra = [x for x in argv if x != "--print-config"]
    if a.sim == "fake":
        raise SystemExit("NAO MCP client configurations require live Webots; use --sim webots")
    key = "orbit-nao-webots"
    if "--robot" not in extra: extra += ["--robot", "nao"]
    if "--sim" not in extra: extra += ["--sim", "webots"]
    # The AI client starts/stops this process; without --keep-alive, every stop drops the single 'orbit_nao' extern
    # controller and Webots falls back to "Waiting for connection". --keep-alive holds the controller across client
    # disconnects, so the house stays connected until Webots closes or the user quits.
    if "--keep-alive" not in extra: extra += ["--keep-alive"]
    block = {"mcpServers": {key:
                            {"command": sys.executable, "args": [os.path.abspath(__file__)] + extra}}}
    print(json.dumps(block, indent=2))
    if "venv" not in sys.executable.lower():
        print("\nNote: this is not a .venv Python. Run it as  .\\.venv\\Scripts\\python.exe orbit_mcp_server.py --print-config", file=sys.stderr)
    return 0

def resolve(a):
    """Check the scene and the flags that only make sense with the live Webots house."""
    from orbit_ros.nao import house
    if a.scene not in house.ROOMS: raise SystemExit(f"--scene must be one of {', '.join(house.ROOMS)}")
    if a.attach_existing and a.sim != "webots":
        raise SystemExit("--attach-existing requires --sim webots")
    return a

def make_session(a):
    if a.sim == "webots":
        # The MCP server is itself the single Webots extern controller ('orbit_nao'); the client keeps this process alive
        # over stdio for the whole session. --keep-alive keeps Webots connected after the client leaves.
        _host, _port, _url = _controller_endpoint()
        print(f"[orbit-mcp] connecting to Webots directly on {_host}:{_port} (extern controller 'orbit_nao', {_url})",
              file=sys.stderr)
    from orbit_ros.nao.humanoid import HumanoidSession
    from orbit_ros.nao.nao_memory import NaoMemory
    mem = False
    if not a.no_memory:
        if a.memory_db:
            mem = NaoMemory(a.memory_db, max_records=a.memory_max_records,
                            retrieval_enabled=not a.no_memory_retrieval, write_after_task=not a.no_memory_write)
        else:
            mem = None   # None = session builds the default results_mcp/nao_memory.db; apply retrieval/write config to it below
    s = HumanoidSession(sim=a.sim, max_calls=a.max_calls, log_dir=a.log_dir, default_scene=a.scene, memory=mem,
                        attach_existing=getattr(a, "attach_existing", False))
    if mem is None and s.memory is not None:                 # the session built the default db: push the config flags onto it
        s.memory.retrieval_enabled = not a.no_memory_retrieval
        s.memory.write_after_task = not a.no_memory_write
        s.memory.max_records = a.memory_max_records
    mdesc = "off" if a.no_memory else (f"on (db={getattr(s.memory,'path','?')}, retrieval={getattr(s.memory,'retrieval_enabled',None)}, "
             f"write_after_task={getattr(s.memory,'write_after_task',None)}, max_records={getattr(s.memory,'max_records',None)})" if s.memory else "off")
    print(f"[orbit-mcp] memory: {mdesc}", file=sys.stderr)
    if a.sim == "webots" and os.environ.get("ORBIT_HOME_DOCK", "1").strip() != "0" and callable(getattr(s, "enable_home_dock", None)):
        s.enable_home_dock()     # between commands: charge on the home station, walk back to it when idle, charging lights
        print("[orbit-mcp] home dock: on (ORBIT_HOME_DOCK=0 turns it off)", file=sys.stderr)
    elif a.sim == "webots":
        print("[orbit-mcp] home dock: OFF (ORBIT_HOME_DOCK=0): no charging, no walk home, the station dashboard gets no live state, "
              "and the simulation only advances during commands", file=sys.stderr)
    return s

def serve(a):
    # Flush any output emitted before the server claims stdout. Otherwise buffered
    # text can be redirected to stderr by the fd swap below on Windows/Python.
    sys.stdout.flush()
    # The protocol owns the real stdout. fd 1 is pointed at stderr so that nothing else (print, Webots' C library) can corrupt it.
    proto_out = os.fdopen(os.dup(1), "wb", buffering=0)
    os.dup2(2, 1); sys.stdout = sys.stderr
    from orbit_ros import monitor
    monitor.setup("mcp-server")
    log = monitor.get("server")
    if a.sim == "webots":
        from orbit_ros import ports
        r = ports.resolve()
        host, port = ports.parse(r["url"])
        up = ports.listening(port, host) if port else False
        (log.info if up else log.error)("Webots controller endpoint %s (port %s, selected by: %s): %s", r["url"], port, r["method"],
                                        "listening" if up else "NOT listening: start the house first (START_STOP_ORBIT.ps1 or orbit_webots.py start)")
    from orbit_ros.nao.mcp_server import HumanoidMcpServer
    s = make_session(a)
    print(f"[orbit-mcp] ORBIT ROS {_version()} MCP server on stdio: robot=nao sim={a.sim}; audit log {s.log_path}", file=sys.stderr)
    server = HumanoidMcpServer(s, _version())
    log.info("MCP server ready on stdio: %d tools, sim=%s, dock=%s", len(server.tool_defs()), a.sim,
             "on" if getattr(s, "dock", None) is not None else "off")
    server.serve(sys.stdin.buffer, proto_out)
    log.info("MCP client disconnected")
    if getattr(s, "dock", None) is not None and not (a.keep_alive and a.sim == "webots" and not s.restart_required):
        try: s.dock.stop()        # the station shows "session closed", not a link fault
        except Exception: pass
    if a.keep_alive and a.sim == "webots" and not s.restart_required:
        _keep_webots_alive(s)
    return 75 if s.restart_required else 0

def _keep_webots_alive(s):
    """Hold the Webots extern controller after the MCP client (or self-test) disconnects.

    Webots drops an extern controller the instant its Python process exits, so without this the house would fall back to
    'Waiting for connection' every time VS Code / Claude stops the server or a self-test finishes. We keep this one process
    (the single 'orbit_nao' controller) alive and keep stepping the simulation until Webots itself ends or the user presses
    Ctrl+C. This only steps the world; it issues no motion and never bypasses the guard, the stop-latch or the call budget.
    """
    # Build the backend explicitly (do NOT use hasattr, which would hide a connection error and silently skip keep-alive).
    try:
        nao = s.nao
    except Exception as e:                              # Webots not reachable: there is nothing to hold open, so report and return.
        print(f"[orbit-mcp] keep-alive: no live Webots controller to hold ({type(e).__name__}: {e}); exiting.", file=sys.stderr)
        return
    _host, _port, _ = _controller_endpoint()
    print(f"[orbit-mcp] client closed; keeping the Webots controller connected on {_host}:{_port} "
          "(Ctrl+C or close Webots to quit)", file=sys.stderr)
    while True:
        try:
            nao.step()
        except KeyboardInterrupt:
            print("[orbit-mcp] keep-alive: Ctrl+C -> releasing the Webots controller.", file=sys.stderr)
            return
        except RuntimeError as e:                       # WebotsNao.step raises this when sup.step() == -1 or Webots reloads.
            print(f"[orbit-mcp] DISCONNECTED: keep-alive lost Webots ({e})", file=sys.stderr)
            s._require_process_restart(e)
            print("[orbit-mcp] RESTART_REQUIRED: release this controller and start a fresh MCP process.", file=sys.stderr)
            return
        except (OSError, ConnectionError) as e:
            print(f"[orbit-mcp] DISCONNECTED: Webots socket error ({type(e).__name__}: {e})", file=sys.stderr)
            s._require_process_restart(e)
            print("[orbit-mcp] RESTART_REQUIRED: release this controller and start a fresh MCP process.", file=sys.stderr)
            return

# ---------------------------------------------------------------------------------------------------------------- self-test
NAO_SCRIPT = [
    ("load_scene", {"scene": "living_room"}),
    ("house_info", {}),
    ("describe_view", {}),
    ("get_pose", {}),
    ("greet", {}),
    ("join_tv_watching", {}),
    ("load_scene", {"scene": "living_room"}),
    ("walk_forward", {"steps": 9}),                   # rejected by the argument check: steps must be 1..6
    ("set_no_go_zone", {"x": 4.85, "y": 3.45, "radius": 0.3}),   # 0.6 m ahead of the docked start
    ("walk_forward", {"steps": 1}),                   # vetoed before motion: the zone is ahead of the start pose
    ("go_to", {"x": 20, "y": 3}),                     # rejected: outside the house
    ("stop_robot", {}),
    ("wave", {}),                                     # rejected: the robot is stopped
    ("get_status", {}),
]
NAO_EXPECT = {7: "rejected", 9: "vetoed", 10: "rejected", 12: "rejected"}

class _Client:
    def __init__(self, argv):
        import subprocess                                    # deferred: only the self-test spawns a child; the serve path never imports it
        self.p = subprocess.Popen(argv, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=sys.stderr, cwd=ROOT)
        self.n = 0
    def request(self, method, params=None):
        self.n += 1
        self.p.stdin.write((json.dumps({"jsonrpc": "2.0", "id": self.n, "method": method, "params": params or {}}) + "\n").encode()); self.p.stdin.flush()
        line = self.p.stdout.readline()
        if not line: raise RuntimeError("the server closed stdout (see the error above)")
        msg = json.loads(line)
        if msg.get("id") != self.n: raise RuntimeError(f"unexpected reply {msg}")
        return msg
    def notify(self, method):
        self.p.stdin.write((json.dumps({"jsonrpc": "2.0", "method": method}) + "\n").encode()); self.p.stdin.flush()
    def close(self, wait=True):
        self.p.stdin.close()
        if wait: self.p.wait(timeout=30)

def selftest(a, argv):
    """Run the self-test; report a server that died early as a clear failure, not a traceback."""
    holder = {}
    try:
        return _selftest(a, argv, holder)
    except (RuntimeError, OSError, ValueError) as e:
        print(f"\nSELF-TEST FAILED: {e}", file=sys.stderr)
        if a.sim == "webots":
            print("The NAO server needs the live Webots house. Run `.\\START_STOP_ORBIT.ps1 -Mode server` (keep its window open) "
                  "and stop any other orbit-nao-webots / benchmark process, then try again.", file=sys.stderr)
        c = holder.get("client")
        if c is not None and c.p.poll() is None:   # reap a server that is still running
            try: c.p.stdin.close()
            except OSError: pass
            try: c.p.wait(timeout=5)
            except Exception: c.p.kill()
        return 1

def _selftest(a, argv, holder):
    child = [sys.executable, os.path.abspath(__file__)] + [x for x in argv if x != "--selftest"]
    print(f"Starting the server the way an AI client does:\n  {' '.join(child)}\n")
    c, ok = _Client(child), True
    holder["client"] = c
    t0 = time.time()
    init = c.request("initialize", {"protocolVersion": "2025-06-18", "capabilities": {}, "clientInfo": {"name": "orbit-selftest", "version": "1"}})
    info = init["result"]["serverInfo"]
    print(f"initialize: {info['name']} {info['version']}, protocol {init['result']['protocolVersion']}")
    c.notify("notifications/initialized")
    tools = [t["name"] for t in c.request("tools/list")["result"]["tools"]]
    print(f"tools/list: {len(tools)} tools: {', '.join(tools)}\n")
    script, expect = NAO_SCRIPT, NAO_EXPECT
    for i, (name, args) in enumerate(script):
        r = c.request("tools/call", {"name": name, "arguments": args})["result"]
        payload = json.loads(r["content"][0]["text"])
        st = payload.get("status", "error" if r["isError"] else "ok") if isinstance(payload, dict) else "ok"
        want = expect.get(i, "ok")
        mark = "OK " if st == want else "BAD"; ok &= st == want
        msg = payload.get("message", "") if isinstance(payload, dict) else ""
        if len(msg) > 160: msg = msg[:157] + "..."
        print(f"{mark} {name} {json.dumps(args)} -> {st}{': ' + msg if msg else ''}")
    r = c.request("tools/call", {"name": "load_scene", "arguments": {"scene": "living_room"}})["result"]
    payload = json.loads(r["content"][0]["text"])
    st = payload.get("status", "error" if r["isError"] else "ok") if isinstance(payload, dict) else "ok"
    ok &= st == "ok"
    print(f"{'OK ' if st == 'ok' else 'BAD'} cleanup load_scene {{\"scene\": \"living_room\"}} -> {st}")
    c.close(wait=not a.keep_alive)
    what = f"NAO, simulator {a.sim}"
    print(f"\n{'SELF-TEST PASSED' if ok else 'SELF-TEST FAILED'} ({time.time() - t0:.1f} s, {what})")
    return 0 if ok else 1

def health_check(a):
    """Fast readiness probe for NAO + Webots.

    Normally this only checks whether the Webots controller endpoint is listening. With
    --verify-robot it briefly takes the project controller lock and reads the
    live pose. Returns 0 when ready and 2 when not ready. For --sim fake there
    is no controller port, so it reports the in-process backend as ready.
    """
    import socket
    if a.sim == "webots":
        host, port, url = _controller_endpoint()
        if port is None:
            print(f"[health] NOT READY: WEBOTS_CONTROLLER_URL={url} is not a tcp:// endpoint; the probe needs host:port.",
                  file=sys.stderr)
            return 2
        lock = None
        try:
            if getattr(a, "verify_robot", False):
                lock = _WebotsControllerLock().acquire()
            with socket.create_connection((host, port), timeout=1.0):
                pass
            if getattr(a, "verify_robot", False):
                from orbit_ros.nao.humanoid import HumanoidSession
                session = HumanoidSession(sim="webots", log_dir=False, memory=False, default_scene=a.scene)
                pose = session.nao.pose()
                print(f"[health] READY: Webots and NAO controller responded at {url}; pose=({pose[0]:.3f}, {pose[1]:.3f}, "
                      f"{pose[2]:.1f} deg, fallen={bool(pose[3])})")
                return 0
            print(f"[health] READY: Webots controller port {port} is listening ({url}); the MCP server can own the "
                  f"'orbit_nao' extern controller.")
            return 0
        except RuntimeError as e:
            print(f"[health] NOT READY: {e}", file=sys.stderr)
            return 2
        except OSError as e:
            print(f"[health] NOT READY: nothing is listening on {host}:{port} "
                  f"({type(e).__name__}: {e}). Run .\\START_STOP_ORBIT.ps1 -Mode server "
                  "(the house must be open before the MCP server connects).", file=sys.stderr)
            return 2
        except (ImportError, ValueError) as e:
            print(f"[health] NOT READY: Webots controller check failed ({type(e).__name__}: {e}).", file=sys.stderr)
            return 2
        finally:
            if lock is not None:
                lock.release()
    print(f"[health] READY: sim={a.sim} uses an in-process backend (no controller port).")
    return 0

def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    a = build_parser().parse_args(argv)
    if a.sim == "webots":
        from orbit_ros import ports
        ports.ensure_env()
    if a.health_check:                      # cheap and non-invasive: no house or tool registry import
        return health_check(a)
    a = resolve(a)
    if a.print_config: return print_config(a, argv)
    if a.health_check: return health_check(a)
    if a.selftest: return selftest(a, argv)
    lock = None
    if a.sim == "webots":
        lock = _WebotsControllerLock().acquire()
    try:
        return serve(a)
    finally:
        if lock is not None:
            lock.release()

if __name__ == "__main__": sys.exit(main())
