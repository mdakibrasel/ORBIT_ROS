"""Start, stop or inspect the ORBIT Webots house on Windows, Linux or macOS.

    python orbit_webots.py start [--port N] [--mode realtime|fast] [--minimize]
    python orbit_webots.py status
    python orbit_webots.py stop

start reuses this project's running Webots; otherwise it takes the default port (ORBIT_WEBOTS_PORT, else 21235) or the next
free one, checks the port the started Webots really listens on (Webots silently moves to another port when
the one asked for is taken) and records that port in .orbit_runtime.json, where the MCP server and the clients find it. stop ends only the Webots
process recorded there, after checking that it runs this project's world.
"""
import argparse, json, os, subprocess, sys, time
ROOT = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, ROOT)
from orbit_ros import ports

WORLD = os.path.join(ROOT, "webots", "worlds", "orbit_house.wbt")


def webots_executable(home, platform=None):
    platform = platform or sys.platform
    if platform.startswith("win"):
        names = [os.path.join(home, "msys64", sub, "bin", exe) for sub in ("mingw64", "ucrt64") for exe in ("webots.exe",)]
    elif platform == "darwin":
        names = [os.path.join(home, "MacOS", "webots"), os.path.join(home, "Contents", "MacOS", "webots")]
    else:
        names = [os.path.join(home, "webots"), os.path.join(home, "bin", "webots")]
    return next((n for n in names if os.path.isfile(n)), None)


def find_webots():
    from orbit_ros.env_config import load_env
    from orbit_ros.nao.webots_env import find_webots_home
    import shutil
    load_env()
    home = find_webots_home()
    exe = webots_executable(home) if home else None
    return exe or shutil.which("webots")


def _process(pid):
    try:
        import psutil
        p = psutil.Process(int(pid))
        return p, " ".join(p.cmdline())
    except Exception:
        return None, ""


def ours(pid):
    p, cmd = _process(pid) if pid else (None, "")
    return p if p is not None and os.path.normcase(WORLD) in os.path.normcase(cmd) else None


def status():
    data = ports.read_runtime()
    host, port, url = ports.endpoint()
    running = bool(data and ours(data.get("pid")) and ports.listening(data["port"]))
    return {"url": url, "port": port, "listening": ports.listening(port) if port else False, "runtime": data,
            "orbit_webots_running": running, "port_risk": ports.port_risk(port) if port else None,
            "dynamic_port_range": ports.dynamic_range()}


def start(port=None, mode="realtime", minimize=False, timeout=90):
    data = ports.read_runtime()
    if data and ours(data.get("pid")) and ports.listening(data["port"]):
        if port is not None and int(port) != int(data["port"]):
            # one managed instance per project (the runtime record holds one): never return or replace the other one
            raise SystemExit(f"ORBIT's Webots is already running on port {data['port']} (pid {data['pid']}); "
                             f"stop it first (orbit_webots.py stop) or use port {data['port']}.")
        return {"status": "running", "port": data["port"], "url": data["url"], "pid": data["pid"]}
    exe = find_webots()
    if not exe:
        raise SystemExit("Webots not found: install Webots R2027a or set WEBOTS_HOME.")
    preferred = ports.default_port() if port is None else int(port)
    risk = ports.port_risk(preferred)
    if risk:
        print(f"[orbit_webots] WARNING: {risk}. Use the default {ports.DEFAULT_PORT} or another port outside that range.",
              file=sys.stderr)
    chosen = ports.choose_port(preferred)
    how = ("--port" if port is not None else "default") if chosen == preferred else f"fallback: {preferred} was busy"
    kw = {"creationflags": getattr(subprocess, "CREATE_NEW_PROCESS_GROUP", 0)} if os.name == "nt" else {"start_new_session": True}
    console = _console_log()
    for attempt in range(1, 4):
        # --stdout/--stderr copy the Webots console (motor-limit warnings, extern controller connect/disconnect) to the
        # launcher's streams, which go to logs/webots/ so they can be checked after a run instead of being lost.
        args = ([exe, f"--mode={mode}", f"--port={chosen}"] + (["--stdout", "--stderr"] if console else [])
                + (["--minimize"] if minimize else []) + [WORLD])
        out = console or subprocess.DEVNULL
        proc = subprocess.Popen(args, stdout=out, stderr=out, **kw)
        opened = _wait_listen(proc, chosen, timeout)
        if opened == chosen:
            break
        # Webots silently moves to the next port when another program started listening on the one asked for between
        # the free check and Webots' start. Its command line would then name the wrong port, so stop this Webots and
        # start again on a port checked free; never record a port Webots was not asked for.
        print(f"[orbit_webots] WARNING: port {chosen} was taken while Webots started (it listens on {opened}); "
              f"restarting on a free port.", file=sys.stderr)
        _kill_tree(proc.pid)
        if attempt == 3:
            raise SystemExit("Webots could not keep a controller port after 3 attempts.")
        how, chosen = f"fallback: {chosen} was taken at start", ports.choose_port(opened + 1)
    pid = _listener_pid(chosen) or proc.pid
    ports.write_runtime(chosen, pid=pid, world=WORLD, selected_by=how)
    if console:
        console.close()     # Webots holds its own copy of the handle
    return {"status": "started", "port": chosen, "url": ports.url_for(chosen), "pid": pid, "selected_by": how,
            "console_log": getattr(console, "name", None)}


def _console_log():
    """An open file in logs/webots/ for the Webots console, or None (then the console is discarded as before)."""
    try:
        d = os.path.join(os.path.dirname(os.path.abspath(__file__)), "logs", "webots")
        os.makedirs(d, exist_ok=True)
        return open(os.path.join(d, time.strftime("webots_console_%Y%m%dT%H%M%S.log")), "ab")
    except OSError:
        return None


def _wait_listen(proc, chosen, timeout):
    """Port the started Webots process tree listens on (chosen..chosen+FALLBACK_SPAN), waiting up to timeout s."""
    t0 = time.time()
    while time.time() - t0 < timeout:
        tree = _tree(proc.pid)
        if proc.poll() is not None and not tree:
            raise SystemExit(f"Webots exited with code {proc.returncode} before opening a port.")
        opened = [p for p in ports.listening_ports([proc.pid] + tree) if chosen <= p <= chosen + ports.FALLBACK_SPAN]
        if opened:
            return chosen if chosen in opened else opened[0]
        time.sleep(0.5)
    raise SystemExit(f"Webots did not open port {chosen} within {timeout} s.")


def _kill_tree(pid):
    try:
        import psutil
        procs = [psutil.Process(pid)] + psutil.Process(pid).children(recursive=True)
    except Exception:
        return
    for q in procs:
        try: q.kill()
        except Exception: pass
    psutil.wait_procs(procs, timeout=15)


def _tree(pid):
    """Child processes of a started launcher (webots.exe starts webots-bin.exe)."""
    try:
        import psutil
        return [c.pid for c in psutil.Process(pid).children(recursive=True)]
    except Exception:
        return []


def _listener_pid(port):
    try:
        import psutil
        for c in psutil.net_connections(kind="tcp"):
            if c.status == psutil.CONN_LISTEN and c.laddr and c.laddr.port == port and c.pid:
                return c.pid
    except Exception:
        pass
    return None


def stop(timeout=20):
    data = ports.read_runtime()
    if not data:
        return {"status": "not_running"}
    p = ours(data.get("pid"))
    if p is None:
        ports.clear_runtime()
        return {"status": "stale_record_removed", "port": data.get("port")}
    import psutil
    procs = [p] + p.children(recursive=True)
    parent = p.parent()
    if parent is not None and os.path.normcase(WORLD) in os.path.normcase(" ".join(parent.cmdline() or [])):
        procs.insert(0, parent)
    for q in procs:
        try: q.terminate()
        except psutil.NoSuchProcess: pass
    _, alive = psutil.wait_procs(procs, timeout=timeout)
    for q in alive:
        try: q.kill()
        except psutil.NoSuchProcess: pass
    t0 = time.time()
    while ports.listening(data["port"]) and time.time() - t0 < timeout:
        time.sleep(0.5)
    ports.clear_runtime()
    return {"status": "stopped", "port": data["port"], "port_free": not ports.listening(data["port"])}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("action", choices=("start", "stop", "status"))
    ap.add_argument("--port", type=int, default=None)
    ap.add_argument("--mode", default="realtime", choices=("realtime", "fast", "pause"))
    ap.add_argument("--minimize", action="store_true")
    a = ap.parse_args(argv)
    result = {"start": lambda: start(a.port, a.mode, a.minimize), "stop": stop, "status": status}[a.action]()
    print(json.dumps(result, indent=1, default=str))
    return 0


if __name__ == "__main__":
    sys.exit(main())
