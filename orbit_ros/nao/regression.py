"""The latest regression result, read from the test reports the test runner writes (logs/tests_<stamp>_<pid>.json).

Used by the station monitor (home_dock.HomeDock): it shows only what a real report says. A report counts as a full run when
every collected test was executed (no NOT RUN or BLOCKED entries), it holds at least MIN_FULL tests and its recorded
command line selected the whole suite; partial runs (-k/-m, a single file or folder such as tests/nao) are ignored. No report -> None, and the monitor says that no full run was found.
"""
import glob, json, os, re, time

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
LOGS = os.path.join(ROOT, "logs")
MIN_FULL = 300
_cache = {"key": None, "value": None, "checked": 0.0}
_VALUE_OPTS = {"-p", "-k", "-m", "-c", "-o", "-W", "-n", "--tb", "--maxfail", "--timeout", "--rootdir", "--basetemp",
               "--deselect", "--ignore", "--durations"}
_WHOLE = {"tests", "tests/", "tests\\", ".", "./"}


def selects_whole_suite(args):
    """False when the pytest arguments name a path below tests/ or a ::test id: such a run never collects the other tests,
    so nothing in the report shows them missing. -k, -m and --deselect need no rule here: the tests they deselect are
    recorded as NOT RUN, and a full run must have none (so `pytest -m "not live"`, which deselects nothing, is full).
    True for `pytest`, `pytest tests -q -x` and the like; reports without recorded args (older runner) count as whole."""
    if not args: return True
    skip = False
    for a in args:
        a = str(a)
        if skip: skip = False; continue
        if a in _VALUE_OPTS: skip = True; continue
        if a.startswith("-"): continue
        if a.rstrip("/\\") in ("tests", ".", ""): continue
        return False                                   # a positional path or node id below the suite
    return True


def latest_full_run(logs=LOGS, max_files=60):
    """{"path", "started", "total", "passed", "failed", "skipped", "tests": [(nodeid, status)]} of the newest full run."""
    files = sorted(glob.glob(os.path.join(logs, "tests_*.json")), key=os.path.getmtime, reverse=True)[:max_files]
    for p in files:
        try:
            with open(p, encoding="utf-8") as f: d = json.load(f)
        except (OSError, ValueError):
            continue
        c = d.get("counts") or {}
        total = sum(int(v) for v in c.values() if isinstance(v, (int, float)))
        if total < MIN_FULL or c.get("NOT RUN", 0) or c.get("BLOCKED", 0): continue
        if not selects_whole_suite(d.get("args")): continue
        return {"path": p, "started": d.get("started", ""), "total": total, "passed": int(c.get("PASSED", 0)),
                "failed": int(c.get("FAILED", 0)), "skipped": int(c.get("SKIPPED", 0)),
                "tests": [(t.get("nodeid", ""), t.get("status", "")) for t in d.get("tests", []) if isinstance(t, dict)]}
    return None


def cached(logs=LOGS, every_s=30.0):
    """latest_full_run(), looked up again at most every `every_s` seconds (the dock publishes several times a second)."""
    now = time.monotonic()
    if _cache["key"] == logs and now - _cache["checked"] < every_s: return _cache["value"]
    _cache.update(key=logs, value=latest_full_run(logs), checked=now)
    return _cache["value"]


def summary(run):
    """'591/591 passed' or '590/591 passed, 1 failed'; None without a run."""
    if not run: return None
    s = f"{run['passed']}/{run['total']} passed"
    if run["failed"]: s += f", {run['failed']} failed"
    return s


def when(run):
    """'06 Dec 07:29 UTC' from the report's start time ('' if it has none)."""
    m = re.match(r"(\d{4})-(\d{2})-(\d{2})T(\d{2}):(\d{2})", (run or {}).get("started", ""))
    if not m: return ""
    months = "Jan Feb Mar Apr May Jun Jul Aug Sep Oct Nov Dec".split()
    return f"{m.group(3)} {months[int(m.group(2)) - 1]} {m.group(4)}:{m.group(5)} UTC"


def for_tool(run, tool, all_tools=()):
    """Tests of that run whose id names the tool: 'go_to_room: 9 tests, all passed' (None if no test names it). Longer
    tool names that contain this one (turn -> turn_to_object) are taken out of the id first, so they do not count."""
    if not run or not tool: return None
    tool = tool.lower()
    longer = sorted((t.lower() for t in all_tools if t.lower() != tool and tool in t.lower()), key=len, reverse=True)
    pat = re.compile(r"(?<![a-z0-9])" + re.escape(tool) + r"(?![a-z0-9])")
    def names_it(nid):
        nid = nid.lower().replace("::", " ")
        for t in longer: nid = nid.replace(t, " ")
        return bool(pat.search(nid))
    hits = [st for nid, st in run["tests"] if names_it(nid)]
    if not hits: return None
    bad = sum(st == "FAILED" for st in hits)
    n = len(hits)
    return f"{tool}: {n} test{'s' if n > 1 else ''}, " + ("all passed" if not bad and all(st == "PASSED" for st in hits)
                                                         else f"{sum(st == 'PASSED' for st in hits)} passed, {bad} failed")
