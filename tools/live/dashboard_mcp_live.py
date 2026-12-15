"""Live check of the monitoring dashboard (orbit_dashboard.py) with the real MCP server and the home dock.

Starts orbit_mcp_server.py --robot nao --sim webots as a stdio MCP server (this script is its client), sends
initialize, tools/list and real tool calls (connection_status, go_to_room kitchen, dock_status), and while each call
runs samples the dashboard's /api/snapshot and takes headless Chrome screenshots. It records what the dashboard
showed next to what the MCP server itself replied, so the two can be compared. Needs the dashboard running
(orbit_dashboard.py, default port 8765) and the ORBIT Webots. Nothing is retried or filtered.

    python tools/live/dashboard_mcp_live.py [dashboard_port]
Writes results_experiments/dashboard_mcp_live_<stamp>/ samples.jsonl, calls.jsonl, summary.json, *.png
"""
import json, os, subprocess, sys, threading, time, urllib.request
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
os.chdir(ROOT)
STAMP = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime())
OUT = os.path.join("results_experiments", f"dashboard_mcp_live_{STAMP}")
PORT = int(sys.argv[1]) if len(sys.argv) > 1 else 8765
CHROME = r"C:\Program Files\Google\Chrome\Application\chrome.exe"


def snap():
    with urllib.request.urlopen(f"http://127.0.0.1:{PORT}/api/snapshot?events=30", timeout=10) as r:
        return json.loads(r.read())


def brief(s):
    st = s.get("status") or {}
    mcp = ((s.get("mcp") or {}).get("servers")) or []
    return {"t": time.time(), "status_available": st.get("available"), "live": st.get("live"),
            "component": st.get("component"), "phase": st.get("phase"), "battery_pct": st.get("battery_pct"),
            "dock_state": st.get("dock_state"), "tool_count": st.get("tool_count"), "port": st.get("port"),
            "command": st.get("command"), "result": st.get("result"), "room": st.get("room"),
            "mcp_servers": [{"pid": m.get("pid"), "parent": m.get("parent")} for m in mcp],
            "webots": {k: (s.get("webots") or {}).get(k) for k in ("running", "port", "listening")}}


def screenshot(name, size="1920,1080"):
    path = os.path.abspath(os.path.join(OUT, name + ".png")).replace("\\", "/")
    prof = os.path.abspath(os.path.join(OUT, "_chrome_" + name))
    for attempt in range(2):           # headless Chrome occasionally hangs: kill its whole tree, retry once, never abort the run
        p = subprocess.Popen([CHROME, "--headless=new", "--disable-gpu", "--hide-scrollbars", f"--user-data-dir={prof}",
                              f"--window-size={size}", "--virtual-time-budget=5000", f"--screenshot={path}",
                              f"http://127.0.0.1:{PORT}/"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        try:
            p.wait(timeout=60)
        except subprocess.TimeoutExpired:
            subprocess.run(["taskkill", "/T", "/F", "/PID", str(p.pid)], capture_output=True)
            print(json.dumps({"screenshot": name, "attempt": attempt + 1, "error": "chrome timed out after 60 s"}), flush=True)
        if os.path.exists(path): break
    subprocess.run(["cmd", "/c", "rmdir", "/s", "/q", prof], capture_output=True)
    return os.path.exists(path)


class Client:
    def __init__(self):
        self.p = subprocess.Popen([sys.executable, "orbit_mcp_server.py", "--robot", "nao", "--sim", "webots"],
                                  stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                  stderr=open(os.path.join(OUT, "server_stderr.txt"), "wb"))
        self.n = 0

    def req(self, method, params=None):
        self.n += 1
        self.p.stdin.write((json.dumps({"jsonrpc": "2.0", "id": self.n, "method": method, "params": params or {}}) + "\n").encode())
        self.p.stdin.flush()
        while True:
            line = self.p.stdout.readline()
            if not line: raise RuntimeError("MCP server closed its output")
            msg = json.loads(line)
            if msg.get("id") == self.n: return msg

    def note(self, method):
        self.p.stdin.write((json.dumps({"jsonrpc": "2.0", "method": method}) + "\n").encode()); self.p.stdin.flush()

    def close(self):
        try: self.p.stdin.close()
        except Exception: pass
        try: self.p.wait(timeout=60)
        except Exception: self.p.kill()


def main():
    os.makedirs(OUT, exist_ok=True)
    samples = open(os.path.join(OUT, "samples.jsonl"), "w", encoding="utf-8")
    calls = open(os.path.join(OUT, "calls.jsonl"), "w", encoding="utf-8")
    label = {"v": "start"}
    stop = threading.Event()

    def sampler():
        while not stop.is_set():
            try: samples.write(json.dumps({"during": label["v"], **brief(snap())}, default=str) + "\n"); samples.flush()
            except Exception as exc: samples.write(json.dumps({"during": label["v"], "error": str(exc)}) + "\n")
            stop.wait(2.0)

    c = Client()
    th = threading.Thread(target=sampler, daemon=True); th.start()
    summary = {"started_utc": STAMP, "dashboard_port": PORT, "calls": [], "screenshots": []}
    try:
        init = c.req("initialize", {"protocolVersion": "2024-11-05", "capabilities": {},
                                    "clientInfo": {"name": "dashboard_mcp_live", "version": "1"}})
        c.note("notifications/initialized")
        tools = c.req("tools/list")
        n_tools = len((tools.get("result") or {}).get("tools") or [])
        summary.update(server=(init.get("result") or {}).get("serverInfo"), tools_listed=n_tools)
        for name, args, shots in (("connection_status", {}, []),
                                  ("go_to_room", {"room": "kitchen"}, [(20, "during_go_to_room"), (60, "during_go_to_room_2")]),
                                  ("detect_objects", {}, []),
                                  ("dock_status", {}, [])):
            label["v"] = name
            timers = [threading.Timer(d, lambda n=n: summary["screenshots"].append([n, screenshot(n)])) for d, n in shots]
            for t in timers: t.start()
            t0 = time.time()
            r = c.req("tools/call", {"name": name, "arguments": args})
            for t in timers: t.cancel()
            res = r.get("result") or {}
            text = "".join(x.get("text", "") for x in res.get("content", []) if isinstance(x, dict))
            try: payload = json.loads(text)
            except ValueError: payload = {"text": text[:500]}
            row = {"tool": name, "args": args, "wall_s": round(time.time() - t0, 1), "is_error": res.get("isError"),
                   "status": payload.get("status") if isinstance(payload, dict) else None,
                   "message": (payload.get("message") if isinstance(payload, dict) else None),
                   "data": payload.get("data") if isinstance(payload, dict) else None}
            calls.write(json.dumps(row, default=str) + "\n"); calls.flush()
            summary["calls"].append({k: row[k] for k in ("tool", "wall_s", "status", "message")})
            print(json.dumps({k: row[k] for k in ("tool", "wall_s", "status", "message")}, default=str), flush=True)
            time.sleep(3)                                   # let the result screen reach the dashboard
            summary["screenshots"].append(["after_" + name, screenshot("after_" + name)])
        label["v"] = "end"
        time.sleep(4)
    finally:
        stop.set(); th.join(timeout=10)
        c.close()
        samples.close(); calls.close()
        json.dump(summary, open(os.path.join(OUT, "summary.json"), "w", encoding="utf-8"), indent=1, default=str)
        print("OUT", OUT, flush=True)


if __name__ == "__main__":
    main()
