"""Live study: which kind of port occupation makes Webots R2027a listen on another port than the one it was given.

    python tools/live/port_collision_live.py [--base 21400]

For each case a fresh Webots (the project world, fast mode, minimised) is started with --port=P while P is occupied in
one way, and the ports its process tree really listens on are read from the operating system:
  free                 nothing on P;
  outgoing_loopback    a client socket bound to 127.0.0.1:P and connected (how an outgoing local connection holds P);
  outgoing_any         a client socket bound to 0.0.0.0:P and connected;
  listener_loopback    a listening socket on 127.0.0.1:P (another server);
  listener_any         a listening socket on 0.0.0.0:P;
  other_webots         a second Webots started with the same --port=P while the first runs.
Every Webots this script starts is stopped again. Output: results_experiments/port_collision_<stamp>/summary.json
"""
import argparse, json, os, socket, subprocess, sys, time
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT); os.chdir(ROOT)
import psutil
import orbit_webots
from orbit_ros import ports

ap = argparse.ArgumentParser(description=__doc__.splitlines()[0]); ap.add_argument("--base", type=int, default=21400)
a = ap.parse_args()
OUT = os.path.join(ROOT, "results_experiments", "port_collision_" + time.strftime("%Y%m%dT%H%M%SZ", time.gmtime()))
os.makedirs(OUT, exist_ok=True)
EXE = orbit_webots.find_webots()
rows = []


def tree(pid):
    try: return [pid] + [c.pid for c in psutil.Process(pid).children(recursive=True)]
    except psutil.NoSuchProcess: return []


def start(port):
    p = subprocess.Popen([EXE, "--mode=fast", "--minimize", "--batch", f"--port={port}", orbit_webots.WORLD],
                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    t0, got = time.time(), []
    while not got and time.time() - t0 < 90:
        got = [q for q in ports.listening_ports(tree(p.pid)) if port <= q <= port + 64]
        if not got: time.sleep(0.5)
    return p, got, round(time.time() - t0, 1)


def stop(p):
    procs = [psutil.Process(q) for q in tree(p.pid) if psutil.pid_exists(q)]
    for q in procs:
        try: q.kill()
        except psutil.NoSuchProcess: pass
    psutil.wait_procs(procs, timeout=15)


def occupy(kind, port):
    held = []
    if kind.startswith("outgoing"):
        srv = socket.socket(); srv.bind(("127.0.0.1", 0)); srv.listen(1)
        cli = socket.socket(); cli.bind(("127.0.0.1" if kind.endswith("loopback") else "0.0.0.0", port))
        cli.connect(srv.getsockname()); acc, _ = srv.accept(); held = [cli, acc, srv]
    elif kind.startswith("listener"):
        s = socket.socket(); s.bind(("127.0.0.1" if kind.endswith("loopback") else "0.0.0.0", port)); s.listen(4); held = [s]
    return held


cases = ["free", "outgoing_loopback", "outgoing_any", "listener_loopback", "listener_any", "other_webots"]
for i, kind in enumerate(cases):
    port = ports.choose_port(a.base + 10 * i, span=8)
    first = None
    if kind == "other_webots":
        first, got0, _ = start(port)
        held = []
    else:
        held = occupy(kind, port)
    p, got, dt = start(port)
    row = {"case": kind, "asked": port, "listens_on": got, "moved": bool(got) and port not in got, "seconds": dt,
           "connect_to_asked_reaches": None}
    if kind == "other_webots":
        row["first_webots_listens_on"] = got0
    say = f"{kind:18s} --port={port} -> listens on {got} ({'MOVED' if row['moved'] else 'same port'}) after {dt} s"
    print(say, flush=True); rows.append(row)
    stop(p)
    if first: stop(first)
    for s in held: s.close()
    time.sleep(1)

json.dump({"webots": EXE, "dynamic_range": ports.dynamic_range(), "rows": rows}, open(os.path.join(OUT, "summary.json"), "w"), indent=1)
print("OUT", OUT)
