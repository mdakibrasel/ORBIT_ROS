"""Live status files for the ORBIT monitoring dashboard (orbit_dashboard.py).

The process that drives the NAO (MCP server, chat, live test scripts) writes three things here; the dashboard only
reads them, so monitoring never talks to Webots or the robot and cannot slow a run down:

  logs/live/status.json      the latest robot / dock / command state, from HomeDock.publish (the same values the
                             station monitor in the house shows), rewritten atomically at most twice a second
  logs/live/events.jsonl     every session event (MCP calls with their results, motions, replans, grasp and approach
                             retries, routines), planner events (plan, llm, validate, repair, tool) and experiment cycles,
                             one JSON line each with a UTC timestamp, rotated at 20 MB (older files are kept)
  logs/live/experiment.json  the stress test / experiment currently running: cycle, passed, failed, per-cycle results

Writing never raises and never blocks the robot: any error disables only that write. ORBIT_LIVE_DIR moves the folder
(the test suite points it at a temporary directory); ORBIT_LIVE_STATUS=0 switches the writer off.
"""
import json, os, sys, threading, time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ROTATE_BYTES = 20 * 1024 * 1024
MAX_FIELD = 4000                      # characters per text value in an event (plans and results can be large)
_lock = threading.Lock()
_state = {"last_status": 0.0, "status_text": None, "component": None, "experiment": None}


def live_dir():
    return os.environ.get("ORBIT_LIVE_DIR") or os.path.join(ROOT, "logs", "live")


def enabled():
    return os.environ.get("ORBIT_LIVE_STATUS", "1") != "0"


def component():
    if _state["component"] is None:
        _state["component"] = os.path.splitext(os.path.basename(sys.argv[0] or "python"))[0] or "python"
    return _state["component"]


def set_component(name):
    _state["component"] = str(name)


_RUN_STAMP = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime())
ROBOT_KINDS = ("call", "motion", "route", "load_scene", "replan")


def run_id():
    """One id per process run: <UTC start>_<component>_<pid>. Every event carries it (auto evidence groups by it)."""
    return f"{_RUN_STAMP}_{component()}_{os.getpid()}"


def _auto_evidence_at_exit():
    """When this process has driven the robot, generate its evidence figures after it ends (orbit_ros/auto_evidence.py,
    started detached so the robot process exits at once). ORBIT_AUTO_EVIDENCE=0 turns it off."""
    if _state.get("atexit") or os.environ.get("ORBIT_AUTO_EVIDENCE", "1").strip() == "0": return
    _state["atexit"] = True
    import atexit
    atexit.register(spawn_auto_evidence)


def spawn_auto_evidence(note="exit"):
    if os.environ.get("ORBIT_AUTO_EVIDENCE", "1").strip() == "0": return None
    try:
        import subprocess
        os.makedirs(os.path.join(ROOT, "logs"), exist_ok=True)
        log = open(os.path.join(ROOT, "logs", "auto_evidence.log"), "ab")
        flags = 0x00000008 | 0x00000200 if os.name == "nt" else 0          # DETACHED_PROCESS | CREATE_NEW_PROCESS_GROUP
        return subprocess.Popen([sys.executable, "-m", "orbit_ros.auto_evidence", "--run", run_id(), "--live-dir", live_dir(),
                                 "--note", note], cwd=ROOT, stdout=log, stderr=log, stdin=subprocess.DEVNULL,
                                creationflags=flags, close_fds=True)
    except Exception:
        return None


def utc_now():
    t = time.time()
    return time.strftime("%Y-%m-%dT%H:%M:%S", time.gmtime(t)) + f".{int(t % 1 * 1000):03d}Z"


def _trim(value, depth=0):
    """JSON-safe copy with long strings and deep structures shortened (an event line stays small)."""
    if isinstance(value, str):
        return value if len(value) <= MAX_FIELD else value[:MAX_FIELD] + f"... [{len(value) - MAX_FIELD} more characters]"
    if isinstance(value, (int, float, bool)) or value is None:
        return value
    if depth > 6:
        return str(value)[:200]
    if isinstance(value, dict):
        return {str(k): _trim(v, depth + 1) for k, v in list(value.items())[:200]}
    if isinstance(value, (list, tuple)):
        items = [_trim(v, depth + 1) for v in list(value)[:200]]
        return items + [f"... {len(value) - 200} more"] if len(value) > 200 else items
    return str(value)[:MAX_FIELD]


def _atomic_write(path, data):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    tmp = f"{path}.{os.getpid()}.tmp"
    with open(tmp, "w", encoding="utf-8") as fh:
        json.dump(data, fh, default=str)
    for _ in range(5):                                    # a reader may hold the file for a moment on Windows
        try:
            os.replace(tmp, path); return True
        except PermissionError:
            time.sleep(0.02)
    try: os.remove(tmp)
    except OSError: pass
    return False


def write_status(data, force=False, min_interval_s=0.5):
    """Replace status.json with `data` (+ time, pid, component). Unchanged data is rewritten once a second at most (a
    heartbeat, so the dashboard can tell a live writer from a stopped one); changed data at most every min_interval_s."""
    if not enabled(): return False
    try:
        now = time.monotonic()
        text = json.dumps(data, sort_keys=True, default=str)
        with _lock:
            changed = text != _state["status_text"]
            gap = now - _state["last_status"]
            if not force and gap < (min_interval_s if changed else 1.0): return False
            _state["last_status"], _state["status_text"] = now, text
        return _atomic_write(os.path.join(live_dir(), "status.json"),
                             {**data, "written_utc": utc_now(), "written_epoch": time.time(), "pid": os.getpid(),
                              "component": component()})
    except Exception:
        return False


def event(kind, **data):
    """Append one event line. kind: call, motion, replan, grasp_retry, plan.llm, experiment, ... (free text)."""
    if not enabled(): return False
    try:
        rec = {"ts": utc_now(), "epoch": round(time.time(), 3), "pid": os.getpid(), "component": component(),
               "run": run_id(), "kind": str(kind), **_trim(data)}
        if kind in ROBOT_KINDS: _auto_evidence_at_exit()
        line = json.dumps(rec, default=str) + "\n"
        path = os.path.join(live_dir(), "events.jsonl")
        with _lock:
            os.makedirs(os.path.dirname(path), exist_ok=True)
            try:
                if os.path.getsize(path) > ROTATE_BYTES:
                    os.replace(path, os.path.join(live_dir(), time.strftime("events_%Y%m%dT%H%M%SZ.jsonl", time.gmtime())))
            except OSError:
                pass
            with open(path, "a", encoding="utf-8") as fh:
                fh.write(line)
        return True
    except Exception:
        return False


class Experiment:
    """Progress of a stress test or experiment, for the dashboard. Every number is counted from results the script
    passes in; nothing is estimated.

        exp = Experiment("grasp_ab", "test_grasp A/B", planned=12, out_dir=OUT)
        exp.cycle("A_old", ok=False, detail={...})     # one finished cycle / trial
        exp.finish()
    """

    def __init__(self, exp_id, title, planned=None, out_dir=None, groups=None):
        self.data = {"id": exp_id, "title": title, "planned": planned, "out_dir": out_dir, "status": "running",
                     "started_utc": utc_now(), "updated_utc": utc_now(), "done": 0, "passed": 0, "failed": 0,
                     "groups": {}, "cycles": [], "pid": os.getpid(), "component": component(), "run": run_id()}
        for g in groups or ():
            self.data["groups"][g] = {"done": 0, "passed": 0, "failed": 0}
        self._save()
        event("experiment", action="start", id=exp_id, title=title, planned=planned, out_dir=out_dir)

    def cycle(self, label, ok, group=None, detail=None):
        d = self.data
        d["done"] += 1; d["passed" if ok else "failed"] += 1
        if group is not None:
            g = d["groups"].setdefault(group, {"done": 0, "passed": 0, "failed": 0})
            g["done"] += 1; g["passed" if ok else "failed"] += 1
        row = {"n": d["done"], "label": label, "group": group, "ok": bool(ok), "utc": utc_now(), "detail": _trim(detail or {})}
        d["cycles"].append(row); d["cycles"] = d["cycles"][-200:]
        d["updated_utc"] = utc_now()
        self._save()
        event("experiment", action="cycle", id=d["id"], **{k: row[k] for k in ("n", "label", "group", "ok")},
              detail=row["detail"])

    def finish(self, status="finished", note=None):
        self.data.update(status=status, updated_utc=utc_now(), finished_utc=utc_now(), note=note)
        self._save()
        event("experiment", action="finish", id=self.data["id"], status=status, done=self.data["done"],
              passed=self.data["passed"], failed=self.data["failed"], note=note)
        spawn_auto_evidence("experiment " + str(self.data["id"]))       # figures now, in case the process is killed later

    def _save(self):
        if not enabled(): return
        try:
            _atomic_write(os.path.join(live_dir(), "experiment.json"), self.data)
            _atomic_write(os.path.join(live_dir(), "experiments", f"{self.data['id']}.json"), self.data)
        except Exception:
            pass
