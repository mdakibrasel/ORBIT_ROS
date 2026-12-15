"""Read-only data layer of the ORBIT monitoring dashboard (orbit_dashboard.py).

Every value comes from a real source, and each section says where from. A source that does not exist or cannot be read
gives None (shown as "no data"), never 0. Nothing here connects to Webots or the controller port, starts a process or
writes a file: monitoring cannot disturb a run.

Sources
  logs/live/status.json, events.jsonl, experiment.json   written by the robot process (orbit_ros/live_status.py)
  .orbit_runtime.json + psutil                           Webots process and the port it listens on (no connection made)
  psutil process table                                   MCP servers, chat and live scripts of this checkout
  logs/llm_usage.db (read-only)                          LLM requests: provider, model, key id, tokens, latency, errors
  logs/tests_*.json                                      pytest reports (PASSED / FAILED / SKIPPED / BLOCKED / NOT RUN)
  configs/tool_manifest.lock                             the MCP tool registry
"""
import csv, glob, io, json, os, sqlite3, time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LIVE_STALE_S = 5.0                     # status older than this: the writer is not publishing (stopped or between runs)
MANIP_TOOLS = ("transfer_chocolate_box", "return_chocolate_box", "recover_missing_boxes", "test_grasp",
               "choose_box_colour", "object_locations", "verify_object_positions")
RECOVERY_EVENTS = ("grasp_retry", "approach_retry", "replan")
SCRIPT_KINDS = (("orbit_mcp_server.py", "MCP server"), ("orbit_chat.py", "text chat"), ("voice_chat.py", "voice chat"),
                ("tools/live/", "live script"), ("tools\\live\\", "live script"), ("orbit_dashboard.py", "dashboard"))


def _paths(root=ROOT, live=None):
    live = live or os.environ.get("ORBIT_LIVE_DIR") or os.path.join(root, "logs", "live")
    return {"root": root, "live": live, "status": os.path.join(live, "status.json"),
            "events": os.path.join(live, "events.jsonl"), "experiment": os.path.join(live, "experiment.json"),
            "experiments": os.path.join(live, "experiments"), "runtime": os.path.join(root, ".orbit_runtime.json"),
            "usage": os.environ.get("ORBIT_USAGE_DB") or os.path.join(root, "logs", "llm_usage.db"),
            "logs": os.path.join(root, "logs"), "manifest": os.path.join(root, "configs", "tool_manifest.lock")}


def _read_json(path, tries=3):
    for _ in range(tries):
        try:
            with open(path, encoding="utf-8") as fh: return json.load(fh)
        except FileNotFoundError:
            return None
        except (OSError, ValueError):
            time.sleep(0.03)                       # being replaced by the writer this moment
    return None


def _pid_alive(pid, written_epoch=None):
    """True when process `pid` runs (and, given written_epoch, started before that write: a reused PID is not it)."""
    try:
        import psutil
    except Exception:
        return None
    try:
        if pid is None: return False
        proc = psutil.Process(int(pid))
        if written_epoch is not None and proc.create_time() > float(written_epoch) + 1.0: return False
        return proc.is_running()
    except psutil.NoSuchProcess:
        return False
    except Exception:
        return None


# ------------------------------------------------------------------------------------------------------ processes
def processes(root=ROOT):
    """ORBIT processes of this checkout: [{pid, kind, script, started_epoch, parent}] (None if psutil is missing)."""
    try:
        import psutil
    except ImportError:
        return None
    out, root_l = [], root.lower()
    for p in psutil.process_iter(["pid", "name", "cmdline", "create_time", "ppid"]):
        try:
            cmd = " ".join(p.info["cmdline"] or [])
            if "python" not in (p.info["name"] or "").lower() or root_l not in cmd.lower() and "orbit_" not in cmd.lower():
                continue
            kind = next((k for marker, k in SCRIPT_KINDS if marker in cmd), None)
            if kind is None: continue
            script = next((a for a in (p.info["cmdline"] or []) if a.endswith(".py")), "")
            parent = None
            try: parent = psutil.Process(p.info["ppid"]).name()
            except Exception: pass
            out.append({"pid": p.info["pid"], "ppid": p.info["ppid"], "kind": kind, "script": os.path.basename(script),
                        "started_epoch": p.info["create_time"], "parent": parent})
        except Exception:
            continue
    # a venv python.exe launcher and its runtime child are one process pair: keep the child
    parents = {r["ppid"] for r in out}
    return [r for r in out if r["pid"] not in parents]


def webots(root=ROOT):
    """{running, pid, port, listening, world, started} from .orbit_runtime.json and the process table (no socket opened)."""
    rt = _read_json(_paths(root)["runtime"])
    if rt is None:
        return {"available": False, "reason": "no .orbit_runtime.json (Webots not started by orbit_webots.py)"}
    pid = rt.get("pid")
    alive = _pid_alive(pid)
    listening = None
    try:
        from orbit_ros import ports
        if alive: listening = int(rt.get("port")) in ports.listening_ports([pid])
    except Exception:
        listening = None
    return {"available": True, "running": alive, "pid": pid, "port": rt.get("port"), "url": rt.get("url"),
            "listening": listening, "world": os.path.basename(rt.get("world") or ""), "started": rt.get("started")}


# ---------------------------------------------------------------------------------------------------- live status
def live_status(paths=None, now=None):
    p = paths or _paths()
    st = _read_json(p["status"])
    if st is None:
        return {"available": False, "reason": "no live status yet (no robot process has run since monitoring was added)"}
    now = time.time() if now is None else now
    age = now - float(st.get("written_epoch") or 0)
    alive = _pid_alive(st.get("pid"), st.get("written_epoch"))
    # live: the process that wrote it is still running (when the process table is unreadable: a recent write).
    # quiet: still running but nothing changed for a while (a session without the home dock writes only on events).
    live = bool(alive) if alive is not None else age <= LIVE_STALE_S
    st.update(available=True, age_s=round(age, 1), writer_alive=alive, live=live,
              quiet=live and age > LIVE_STALE_S)
    return st


def tool_registry(paths=None):
    p = paths or _paths()
    d = _read_json(p["manifest"])
    if not isinstance(d, dict): return None
    tools = d.get("tools") or []
    names = sorted(tools) if isinstance(tools, dict) else sorted(
        t if isinstance(t, str) else t.get("name") for t in tools if isinstance(t, (str, dict)))
    return {"count": len(names), "names": names, "source": "configs/tool_manifest.lock (robot tools; the MCP server adds "
                                                         "meta-tool, memory, task and internet tools)"}


# --------------------------------------------------------------------------------------------------------- events
def read_events(paths=None, limit=400, since_epoch=None, max_bytes=4 * 1024 * 1024):
    """The newest events (oldest first), at most `limit`; only those after since_epoch if given."""
    p = paths or _paths()
    try:
        size = os.path.getsize(p["events"])
    except OSError:
        return None
    with open(p["events"], "rb") as fh:
        if size > max_bytes: fh.seek(size - max_bytes)
        data = fh.read().decode("utf-8", errors="replace")
    lines = data.splitlines()
    if size > max_bytes and lines: lines = lines[1:]               # first line may be cut
    out = []
    for line in lines:
        try: e = json.loads(line)
        except ValueError: continue
        if since_epoch is not None and float(e.get("epoch") or 0) <= since_epoch: continue
        out.append(e)
    return out[-limit:]


def describe(e):
    """One readable line per event: (category, title, status, text)."""
    k = e.get("kind", "")
    if k == "call":
        c = e.get("call") or {}
        args = c.get("args") or {}
        a = ", ".join(f"{x}={v}" for x, v in args.items() if x != "experimental")
        return "call", f"{c.get('tool')}({a})", e.get("status"), str(e.get("message") or "")
    if k.startswith("plan."):
        sub = k[5:]
        if sub == "llm": return "llm", "LLM planning request", "ok" if e.get("got_json") else "failed", f"mode {e.get('mode')}" + (f", repair {e.get('repair')}" if e.get("repair") else "")
        if sub == "plan":
            steps = ((e.get("plan") or {}).get("steps") or [])
            return "llm", "plan" + (" (repaired)" if e.get("spliced") else ""), "ok", " -> ".join(f"{s.get('tool')}" for s in steps if isinstance(s, dict))
        if sub == "repair": return "recovery", "plan repair", "running", f"step {e.get('step')}, cause {e.get('cause')}"
        if sub == "validate":
            iss = e.get("issues") or []
            return "llm", "plan validation", "ok" if not iss else "failed", "; ".join(str(i.get("msg", i)) for i in iss[:3]) if iss else "no issues"
        if sub == "tool": return "call", f"plan step {e.get('step')}: {e.get('tool')}", e.get("status"), str(e.get("reason") or "")
        return "llm", f"planner: {sub}", e.get("status"), str({x: v for x, v in e.items() if x not in ("ts", "epoch", "pid", "component", "kind")})[:200]
    if k in RECOVERY_EVENTS:
        return "recovery", k.replace("_", " "), "retry", str(e.get("reason") or e.get("recovery") or "")
    if k == "experiment":
        if e.get("action") == "cycle":
            return "experiment", f"{e.get('id')} #{e.get('n')} {e.get('label')}", "ok" if e.get("ok") else "failed", str(e.get("group") or "")
        return "experiment", f"{e.get('id')}: {e.get('action')}", e.get("status") or "", str(e.get("title") or e.get("note") or "")
    if k == "motion":
        pose = e.get("pose") if isinstance(e.get("pose"), dict) else {}
        where = (f"at x {pose['x']:.2f} y {pose['y']:.2f}" + (f", {pose.get('room')}" if pose.get("room") else "")
                 if isinstance(pose.get("x"), (int, float)) and isinstance(pose.get("y"), (int, float)) else "")
        msg = str(e.get("message") or "")
        return "motion", e.get("motion") or "motion", e.get("status"), "; ".join(x for x in (where, "" if msg == e.get("motion") else msg) if x)
    return "other", k, e.get("status"), str(e.get("message") or "")


def event_rows(events):
    rows = []
    for e in events or []:
        cat, title, status, text = describe(e)
        rows.append({"ts": e.get("ts"), "epoch": e.get("epoch"), "component": e.get("component"), "pid": e.get("pid"),
                     "kind": e.get("kind"), "category": cat, "title": title, "status": status, "text": text,
                     "wall_s": e.get("wall_s")})
    return rows


def manipulation(events):
    """Grasp, lift, transfer, placement, return and recovery results from the call events (measured values only)."""
    if events is None: return None
    rows, retries = [], {k: 0 for k in RECOVERY_EVENTS}
    for e in events:
        k = e.get("kind")
        if k in retries: retries[k] += 1
        if k != "call": continue
        c = e.get("call") or {}
        if c.get("tool") not in MANIP_TOOLS: continue
        d = e.get("data") if isinstance(e.get("data"), dict) else {}
        rows.append({"ts": e.get("ts"), "tool": c.get("tool"), "args": c.get("args"), "status": e.get("status"),
                     "message": e.get("message"), "placement_error_m": d.get("placement_error_m"),
                     "lift_m": d.get("lift_m"), "finger_contacts": d.get("finger_contacts"),
                     "box_center": d.get("box_center"), "placed_at": d.get("placed_at"),
                     "recovered": d.get("recovered"), "wall_s": e.get("wall_s")})
    return {"rows": rows[-50:], "retries_in_window": retries}


def experiment(paths=None):
    p = paths or _paths()
    cur = _read_json(p["experiment"])
    hist = []
    for f in sorted(glob.glob(os.path.join(p["experiments"], "*.json")), key=os.path.getmtime, reverse=True)[:20]:
        d = _read_json(f)
        if isinstance(d, dict):
            hist.append({k: d.get(k) for k in ("id", "title", "status", "planned", "done", "passed", "failed", "groups",
                                                "started_utc", "updated_utc", "out_dir")})
    if cur is not None:
        alive = _pid_alive(cur.get("pid"))
        if cur.get("status") == "running" and alive is False:
            cur = {**cur, "status": "stopped (process ended without finishing)"}
        done = cur.get("done") or 0
        cur["success_rate"] = None if not done else round(cur.get("passed", 0) / done, 3)
    return {"current": cur, "history": hist}


# ------------------------------------------------------------------------------------------------------------ LLM
def llm_usage(paths=None, window_s=24 * 3600, now=None):
    """Latest request and totals per provider/model/key over the window, from logs/llm_usage.db (opened read-only).
    key_id is the key's label (e.g. groq#1), never the key."""
    p = paths or _paths()
    if not os.path.exists(p["usage"]):
        return {"available": False, "reason": "no LLM usage database"}
    now = time.time() if now is None else now
    try:
        con = sqlite3.connect(f"file:{p['usage']}?mode=ro", uri=True, timeout=2)
        try:
            con.row_factory = sqlite3.Row
            last = con.execute("SELECT * FROM requests ORDER BY t DESC LIMIT 1").fetchone()
            rows = con.execute(
                "SELECT provider, model, COALESCE(key_id,'') AS key_id, COUNT(*) AS requests, "
                "SUM(status='ok') AS ok, SUM(status!='ok') AS errors, SUM(prompt_tokens) AS prompt_tokens, "
                "SUM(completion_tokens) AS completion_tokens, SUM(total_tokens) AS total_tokens, "
                "SUM(estimated) AS estimated, AVG(latency_s) AS avg_latency_s, MAX(t) AS last_t "
                "FROM requests WHERE t >= ? GROUP BY provider, model, key_id ORDER BY last_t DESC", (now - window_s,)).fetchall()
            recent = con.execute("SELECT t, provider, model, key_id, status, http_code, total_tokens, latency_s, operation, "
                                 "reason FROM requests ORDER BY t DESC LIMIT 15").fetchall()
        finally:
            con.close()
    except sqlite3.Error as exc:
        return {"available": False, "reason": f"usage database not readable: {exc}"}
    fmt = lambda r: {k: r[k] for k in r.keys()}
    return {"available": True, "window_h": window_s / 3600, "latest": fmt(last) if last else None,
            "by_model": [fmt(r) for r in rows], "recent": [fmt(r) for r in recent]}


# ---------------------------------------------------------------------------------------------------------- tests
def test_reports(paths=None, n=8):
    """Newest pytest reports with their five counts; the newest FULL run (orbit_ros/nao/regression.py rule) separately."""
    p = paths or _paths()
    files = sorted(glob.glob(os.path.join(p["logs"], "tests_*.json")), key=os.path.getmtime, reverse=True)
    if not files: return {"available": False, "reason": "no pytest report in logs/"}
    out = []
    for f in files[:n]:
        d = _read_json(f)
        if not isinstance(d, dict): continue
        c = d.get("counts") or {}
        try:
            from orbit_ros.nao.regression import selects_whole_suite
            whole = selects_whole_suite(d.get("args"))
        except Exception:
            whole = None
        out.append({"file": os.path.basename(f), "started": d.get("started"), "duration_s": d.get("duration_s"),
                    "args": " ".join(str(a) for a in (d.get("args") or [])), "whole_suite": whole,
                    "PASSED": c.get("PASSED", 0), "FAILED": c.get("FAILED", 0), "SKIPPED": c.get("SKIPPED", 0),
                    "BLOCKED": c.get("BLOCKED", 0), "NOT RUN": c.get("NOT RUN", 0),
                    "total": sum(int(v) for v in c.values() if isinstance(v, (int, float))),
                    "failed_tests": [t.get("nodeid") for t in d.get("tests", []) if isinstance(t, dict)
                                     and t.get("status") in ("FAILED", "BLOCKED")][:10]})
    full = None
    try:
        from orbit_ros.nao import regression
        run = regression.latest_full_run(p["logs"])
        if run: full = {"file": os.path.basename(run["path"]), "started": run["started"], "total": run["total"],
                        "passed": run["passed"], "failed": run["failed"], "skipped": run["skipped"]}
    except Exception:
        full = None
    return {"available": True, "reports": out, "latest_full_run": full}


# ---------------------------------------------------------------------------------------------------- aggregate
def snapshot(root=ROOT, live=None, event_limit=400):
    p = _paths(root, live)
    events = read_events(p, limit=4000)
    procs = processes(root)
    mcp = [r for r in (procs or []) if r["kind"] == "MCP server"]
    return {
        "generated_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()), "generated_epoch": time.time(),
        "webots": webots(root), "status": live_status(p), "processes": procs,
        "mcp": {"servers": mcp, "registry": tool_registry(p)} if procs is not None else None,
        "events": None if events is None else event_rows(events[-event_limit:]),
        "events_total_in_window": None if events is None else len(events),
        "manipulation": manipulation(events), "experiment": experiment(p),
        "llm": llm_usage(p), "tests": test_reports(p),
    }


def summary(snap):
    """Final experiment summary (plain dict, for JSON export): counted from the snapshot's real records only."""
    ev = snap.get("events") or []
    calls = [r for r in ev if r["kind"] == "call"]
    by_status = {}
    for r in calls: by_status[r["status"]] = by_status.get(r["status"], 0) + 1
    exp = (snap.get("experiment") or {}).get("current")
    tests = snap.get("tests") or {}
    return {"generated_utc": snap.get("generated_utc"),
            "experiment": None if not exp else {k: exp.get(k) for k in ("id", "title", "status", "planned", "done", "passed",
                                                                        "failed", "success_rate", "groups", "started_utc",
                                                                        "updated_utc", "out_dir")},
            "calls_in_window": len(calls), "calls_by_status": by_status,
            "manipulation": snap.get("manipulation"),
            "llm_latest": (snap.get("llm") or {}).get("latest"), "llm_by_model": (snap.get("llm") or {}).get("by_model"),
            "latest_test_report": (tests.get("reports") or [None])[0], "latest_full_test_run": tests.get("latest_full_run"),
            "webots": snap.get("webots"), "robot": {k: (snap.get("status") or {}).get(k) for k in
                                                     ("phase", "battery_pct", "docked", "xy", "room", "posture", "fallen",
                                                      "carrying", "written_utc", "live")}}


def _cell(v):
    """CSV cell; text starting like a spreadsheet formula is prefixed with ' so it is shown, never evaluated."""
    return "'" + v if isinstance(v, str) and v[:1] in ("=", "+", "-", "@", "\t", "\r") else v


def events_csv(rows):
    buf = io.StringIO()
    w = csv.writer(buf)
    w.writerow(["ts_utc", "component", "pid", "kind", "category", "title", "status", "text", "wall_s"])
    for r in rows or []:
        w.writerow([_cell(r.get(k)) for k in ("ts", "component", "pid", "kind", "category", "title", "status", "text",
                                              "wall_s")])
    return buf.getvalue()
