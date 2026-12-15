"""ORBIT ROS live monitoring and experiment dashboard (local web page).

    .\\.venv\\Scripts\\python.exe scripts/orbit_dashboard.py            then open http://127.0.0.1:8765
    .\\.venv\\Scripts\\python.exe scripts/orbit_dashboard.py --port 8770 --open

Read-only: it reads the files the robot process writes (logs/live, see orbit_ros/live_status.py), the Webots runtime
record, the process table, the LLM usage database and the pytest reports (orbit_ros/dashboard_data.py). It never
connects to Webots or the controller port, so it can run beside the MCP server, a chat or a stress test without
affecting them. It listens on 127.0.0.1 only.

Endpoints: /  (the page)   /api/snapshot?events=N   /api/events?since=EPOCH
           /export/events.csv   /export/snapshot.json   /export/summary.json
"""
import argparse, json, os, sys, threading, time, webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))   # repository root
sys.path.insert(0, ROOT)
from orbit_ros import dashboard_data as data

PAGE = os.path.join(ROOT, "orbit_ros", "dashboard", "index.html")
DEFAULT_PORT = int(os.environ.get("ORBIT_DASHBOARD_PORT", "8765"))
_cache = {"t": 0.0, "snap": None, "lock": threading.Lock()}


def snapshot(max_age_s=0.8, events=400):
    """One snapshot shared by all requests within max_age_s (several open pages do not multiply the file reads)."""
    with _cache["lock"]:
        if _cache["snap"] is None or time.monotonic() - _cache["t"] > max_age_s or _cache.get("n") != events:
            _cache.update(snap=data.snapshot(event_limit=events), t=time.monotonic(), n=events)
        return _cache["snap"]


class Handler(BaseHTTPRequestHandler):
    server_version = "ORBITDashboard/1.0"

    def log_message(self, fmt, *args):       # quiet console; errors still reach stderr through send_error
        pass

    def _send(self, code, body, ctype, filename=None):
        raw = body.encode("utf-8") if isinstance(body, str) else body
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(raw)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        if filename: self.send_header("Content-Disposition", f'attachment; filename="{filename}"')
        self.end_headers()
        self.wfile.write(raw)

    def do_GET(self):
        u = urlparse(self.path)
        q = parse_qs(u.query)
        stamp = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime())
        try:
            if u.path in ("/", "/index.html"):
                with open(PAGE, encoding="utf-8") as fh: return self._send(200, fh.read(), "text/html; charset=utf-8")
            if u.path == "/api/snapshot":
                n = max(10, min(2000, int((q.get("events") or ["400"])[0])))
                return self._send(200, json.dumps(snapshot(events=n), default=str), "application/json")
            if u.path == "/api/events":
                since = float((q.get("since") or ["0"])[0])
                ev = data.read_events(limit=2000, since_epoch=since)
                return self._send(200, json.dumps({"events": None if ev is None else data.event_rows(ev)}, default=str),
                                  "application/json")
            if u.path == "/export/events.csv":
                ev = data.read_events(limit=100000, max_bytes=64 * 1024 * 1024)
                return self._send(200, data.events_csv(data.event_rows(ev)), "text/csv; charset=utf-8",
                                  f"orbit_events_{stamp}.csv")
            if u.path == "/export/snapshot.json":
                return self._send(200, json.dumps(data.snapshot(event_limit=2000), indent=1, default=str),
                                  "application/json", f"orbit_snapshot_{stamp}.json")
            if u.path == "/export/summary.json":
                return self._send(200, json.dumps(data.summary(data.snapshot(event_limit=4000)), indent=1, default=str),
                                  "application/json", f"orbit_experiment_summary_{stamp}.json")
            return self._send(404, "not found", "text/plain; charset=utf-8")
        except (BrokenPipeError, ConnectionResetError):
            pass
        except Exception as exc:                        # report, never crash the server
            try: self._send(500, json.dumps({"error": f"{type(exc).__name__}: {exc}"}), "application/json")
            except Exception: pass


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--port", type=int, default=DEFAULT_PORT)
    ap.add_argument("--open", action="store_true", help="open the page in the default browser")
    a = ap.parse_args(argv)
    srv = ThreadingHTTPServer(("127.0.0.1", a.port), Handler)
    srv.daemon_threads = True
    url = f"http://127.0.0.1:{a.port}/"
    print(f"ORBIT dashboard: {url}  (read-only; Ctrl+C stops)", flush=True)
    if a.open: webbrowser.open(url)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        srv.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
