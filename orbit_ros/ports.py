"""Webots controller port selection and discovery, shared by the launchers, the MCP server and the clients.

Order used to find the controller endpoint:
  1. WEBOTS_CONTROLLER_URL, when set;
  2. the port recorded by the launcher that started Webots (.orbit_runtime.json), if it is still listening;
  3. the default port (ORBIT_WEBOTS_PORT, else DEFAULT_PORT = 21235).
A launcher takes the default port when it is free and otherwise the next free one; it never stops a process it did not
start.

Why 21235 (port study of 6 Dec 2026, results_experiments/port_study_20261206/ and port_collision_*): when another
program listens on the port given with --port, Webots R2027a silently listens on the next free port instead (measured:
a listener on 127.0.0.1 or 0.0.0.0, or a second Webots, moves it; an outgoing connection that holds the port as its local
port does not). The operating system hands out ports of its dynamic ("ephemeral") range to every program that opens a
listener without naming a port. On the development machine that range is 1024-15000, so the earlier default 1235 (and
1236 ...) could be given to any program at any moment; Webots then opened another port than the one asked for, and the
launcher waited for it or reached the other program. 21235 lies outside every common dynamic range (Windows default
49152-65535, Linux 32768-60999, macOS 49152-65535, and the 1024-15000 seen here), so the system never hands it out; only
a program that asks for 21235 itself can take it. A launcher still checks the port the Webots it started really listens
on (`listening_ports`) and starts again on a free port if Webots moved, and `port_risk` reports a configured port that
lies in this machine's dynamic or excluded range.
"""
import json, os, re, socket, subprocess, sys, time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RUNTIME_FILE = os.path.join(ROOT, ".orbit_runtime.json")
HOST = "127.0.0.1"
ROBOT_NAME = "orbit_nao"
DEFAULT_PORT = 21235
FALLBACK_SPAN = 64


def default_port():
    try:
        return int(os.environ.get("ORBIT_WEBOTS_PORT", "") or DEFAULT_PORT)
    except ValueError:
        return DEFAULT_PORT


_RANGES = {}


def _run(cmd):
    try:
        return subprocess.run(cmd, capture_output=True, text=True, timeout=10).stdout
    except (OSError, subprocess.SubprocessError):
        return ""


def dynamic_range():
    """(first, last) of this machine's dynamic (ephemeral) TCP port range, or None if it cannot be read."""
    if "dynamic" not in _RANGES:
        rng = None
        if os.name == "nt":
            out = _run(["netsh", "int", "ipv4", "show", "dynamicport", "tcp"])
            nums = [int(n) for n in re.findall(r":\s*(\d+)", out)]
            if len(nums) >= 2: rng = (nums[0], nums[0] + nums[1] - 1)
        elif sys.platform.startswith("linux"):
            try:
                with open("/proc/sys/net/ipv4/ip_local_port_range") as fh:
                    a, b = fh.read().split()[:2]; rng = (int(a), int(b))
            except (OSError, ValueError):
                pass
        elif sys.platform == "darwin":
            lo = _run(["sysctl", "-n", "net.inet.ip.portrange.first"]).strip()
            hi = _run(["sysctl", "-n", "net.inet.ip.portrange.last"]).strip()
            if lo.isdigit() and hi.isdigit(): rng = (int(lo), int(hi))
        _RANGES["dynamic"] = rng
    return _RANGES["dynamic"]


def excluded_ranges():
    """Port ranges Windows reserves (Hyper-V, WSL, administrators); empty elsewhere or if unreadable."""
    if "excluded" not in _RANGES:
        out = _run(["netsh", "int", "ipv4", "show", "excludedportrange", "protocol=tcp"]) if os.name == "nt" else ""
        _RANGES["excluded"] = [(int(a), int(b)) for a, b in re.findall(r"^\s*(\d+)\s+(\d+)", out, re.M)]
    return _RANGES["excluded"]


def port_risk(port):
    """Why `port` is unsafe for Webots on this machine (None if it is not): inside the dynamic range, so the system may
    give it to any program's listener, or inside a reserved range."""
    port = int(port)
    rng = dynamic_range()
    if rng and rng[0] <= port <= rng[1]:
        return (f"port {port} is inside this machine's dynamic (ephemeral) port range {rng[0]}-{rng[1]}: the system may give it "
                f"to any program's listener, and Webots then silently listens on another port")
    for a, b in excluded_ranges():
        if a <= port <= b:
            return f"port {port} is inside a range reserved by Windows ({a}-{b})"
    return None


def listening_ports(pids):
    """Ports on which any of the given processes listens (the port a started Webots really opened)."""
    pids = {int(p) for p in pids if p}
    try:
        import psutil
        return sorted({c.laddr.port for c in psutil.net_connections(kind="tcp")
                       if c.status == psutil.CONN_LISTEN and c.pid in pids and c.laddr})
    except Exception:
        return []


def listening(port, host=HOST, timeout=0.5):
    try:
        with socket.create_connection((host, int(port)), timeout=timeout):
            return True
    except OSError:
        return False


def is_free(port, host=HOST):
    """True when nothing listens on the port and it can be bound."""
    if listening(port, host, timeout=0.2):
        return False
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    try:
        if os.name == "nt":
            s.setsockopt(socket.SOL_SOCKET, getattr(socket, "SO_EXCLUSIVEADDRUSE", socket.SO_REUSEADDR), 1)
        s.bind((host, int(port)))
        return True
    except OSError:
        return False
    finally:
        s.close()


def choose_port(preferred=None, span=FALLBACK_SPAN, host=HOST):
    """The preferred port if it is free, else the next free one; fallback ports inside the dynamic or a reserved range
    are skipped (they could be taken again at any moment)."""
    preferred = default_port() if preferred is None else int(preferred)
    for port in range(preferred, min(preferred + span, 65535) + 1):
        if port != preferred and port_risk(port):
            continue
        if is_free(port, host):
            return port
    raise RuntimeError(f"no free port in {preferred}..{preferred + span}")


def url_for(port, host=HOST):
    return f"tcp://{host}:{int(port)}/{ROBOT_NAME}"


def parse(url):
    m = re.match(r"^tcp://([^:/]+):(\d+)(?:/|$)", url or "")
    return (m.group(1), int(m.group(2))) if m else (None, None)


def read_runtime():
    try:
        with open(RUNTIME_FILE, encoding="utf-8") as fh:
            data = json.load(fh)
        return data if isinstance(data.get("port"), int) else None
    except (OSError, ValueError, AttributeError):
        return None


def write_runtime(port, pid=None, world=None, host=HOST, selected_by=None):
    data = {"port": int(port), "host": host, "url": url_for(port, host), "pid": pid, "world": world, "selected_by": selected_by,
            "platform": sys.platform, "started": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())}
    tmp = RUNTIME_FILE + ".tmp"
    with open(tmp, "w", encoding="utf-8") as fh:
        json.dump(data, fh, indent=1)
    os.replace(tmp, RUNTIME_FILE)
    return data


def clear_runtime(port=None):
    data = read_runtime()
    if data is None or port is None or data.get("port") == int(port):
        try:
            os.remove(RUNTIME_FILE)
        except OSError:
            pass


def resolve():
    """{'url', 'method'}: how the controller endpoint was chosen."""
    explicit = os.environ.get("WEBOTS_CONTROLLER_URL")
    if explicit:
        return {"url": explicit, "method": os.environ.get("ORBIT_PORT_METHOD", "WEBOTS_CONTROLLER_URL")}
    data = read_runtime()
    if data and listening(data["port"], data.get("host") or HOST):
        how = data.get("selected_by") or "launcher"
        return {"url": url_for(data["port"], data.get("host") or HOST), "method": f"runtime record ({how})"}
    how = "ORBIT_WEBOTS_PORT" if os.environ.get("ORBIT_WEBOTS_PORT") else "default"
    return {"url": url_for(default_port()), "method": how}


def controller_url():
    return resolve()["url"]


def endpoint():
    """(host, port, url) of the controller endpoint; host and port are None for a non-TCP URL."""
    url = controller_url()
    host, port = parse(url)
    return host, port, url


def ensure_env():
    """Fix WEBOTS_CONTROLLER_URL for this process (and its children) before the Webots controller library reads it."""
    r = resolve()
    os.environ["WEBOTS_CONTROLLER_URL"] = r["url"]
    os.environ["ORBIT_PORT_METHOD"] = r["method"]
    return r["url"]
