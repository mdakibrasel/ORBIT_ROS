"""Live monitoring dashboard: the writer (orbit_ros/live_status.py), the read-only aggregator
(orbit_ros/dashboard_data.py) and the HTTP server (orbit_dashboard.py). No robot, no Webots."""
import csv, io, json, os, sqlite3, threading, time, urllib.request

import pytest

from orbit_ros import dashboard_data as dd
from orbit_ros import live_status


@pytest.fixture
def live(tmp_path, monkeypatch):
    d = tmp_path / "live"
    monkeypatch.setenv("ORBIT_LIVE_DIR", str(d))
    monkeypatch.setenv("ORBIT_LIVE_STATUS", "1")
    monkeypatch.setitem(live_status._state, "status_text", None)
    monkeypatch.setitem(live_status._state, "last_status", 0.0)
    return d


def paths(tmp_path, live_dir):
    root = tmp_path / "root"
    (root / "logs").mkdir(parents=True, exist_ok=True)
    p = dd._paths(str(root), str(live_dir))
    p["usage"] = str(tmp_path / "usage.db")
    return p


def test_writer_status_and_events(live):
    assert live_status.write_status({"phase": "idle", "battery_pct": None}, force=True)
    st = json.load(open(live / "status.json", encoding="utf-8"))
    assert st["phase"] == "idle" and st["battery_pct"] is None and st["pid"] == os.getpid() and "written_epoch" in st
    live_status.event("call", call={"tool": "go_to", "args": {"x": 1}}, status="ok", message="arrived", wall_s=2.5)
    rows = [json.loads(l) for l in open(live / "events.jsonl", encoding="utf-8")]
    assert rows[-1]["kind"] == "call" and rows[-1]["status"] == "ok" and rows[-1]["pid"] == os.getpid()


def test_writer_throttles_unchanged_status(live):
    assert live_status.write_status({"a": 1}, force=True)
    assert not live_status.write_status({"a": 1})          # unchanged within 1 s: no rewrite
    assert not live_status.write_status({"a": 2})          # changed within 0.5 s: skipped
    assert live_status.write_status({"a": 2}, force=True)


def test_writer_disabled_writes_nothing(live, monkeypatch):
    monkeypatch.setenv("ORBIT_LIVE_STATUS", "0")
    assert not live_status.write_status({"a": 1}, force=True)
    live_status.event("x")
    assert not (live / "status.json").exists() and not (live / "events.jsonl").exists()


def test_experiment_counts_only_reported_cycles(live, tmp_path):
    exp = live_status.Experiment("t1", "unit", planned=4, groups=("A", "B"))
    exp.cycle("1", True, group="A"); exp.cycle("2", False, group="B"); exp.cycle("3", True, group="A")
    p = paths(tmp_path, live)
    cur = dd.experiment(p)["current"]
    assert (cur["done"], cur["passed"], cur["failed"], cur["planned"]) == (3, 2, 1, 4)
    assert cur["success_rate"] == pytest.approx(0.667, abs=1e-3)
    assert cur["groups"]["A"] == {"done": 2, "passed": 2, "failed": 0} and cur["status"] == "running"
    exp.finish()
    assert dd.experiment(p)["current"]["status"] == "finished"
    assert dd.experiment(p)["history"][0]["id"] == "t1"


def test_experiment_of_a_dead_process_is_marked_stopped(live, tmp_path):
    exp = live_status.Experiment("t2", "unit")
    exp.cycle("1", True)
    f = live / "experiment.json"
    d = json.load(open(f, encoding="utf-8")); d["pid"] = 999999999
    json.dump(d, open(f, "w", encoding="utf-8"))
    assert dd.experiment(paths(tmp_path, live))["current"]["status"].startswith("stopped")


def test_no_data_is_not_zero(tmp_path):
    p = paths(tmp_path, tmp_path / "empty_live")
    assert dd.live_status(p)["available"] is False
    assert dd.read_events(p) is None and dd.manipulation(None) is None
    assert dd.experiment(p) == {"current": None, "history": []}
    assert dd.llm_usage(p)["available"] is False
    assert dd.test_reports(p)["available"] is False


def test_status_of_ended_writer_is_not_live(live, tmp_path):
    live_status.write_status({"phase": "busy"}, force=True)
    p = paths(tmp_path, live)
    st = dd.live_status(p)
    assert st["live"] is True and st["writer_alive"] is True
    f = live / "status.json"
    d = json.load(open(f, encoding="utf-8")); d["pid"] = 999999999
    json.dump(d, open(f, "w", encoding="utf-8"))
    st = dd.live_status(p)
    assert st["live"] is False and st["writer_alive"] is False


def test_event_rows_and_manipulation(live, tmp_path):
    live_status.event("call", call={"tool": "transfer_chocolate_box", "args": {"colour": "red", "experimental": True}},
                      status="ok", message="placed", data={"placement_error_m": 0.0024}, wall_s=80.1)
    live_status.event("grasp_retry", reason="no opposing contacts")
    live_status.event("plan.llm", mode="plan", got_json=True)
    live_status.event("experiment", action="cycle", id="e", n=1, label="x", ok=False)
    ev = dd.read_events(paths(tmp_path, live))
    rows = dd.event_rows(ev)
    assert [r["category"] for r in rows] == ["call", "recovery", "llm", "experiment"]
    assert rows[0]["title"] == "transfer_chocolate_box(colour=red)" and rows[3]["status"] == "failed"
    m = dd.manipulation(ev)
    assert m["rows"][0]["placement_error_m"] == 0.0024 and m["retries_in_window"]["grasp_retry"] == 1
    assert m["rows"][0]["lift_m"] is None                     # not measured: None, never 0


def test_read_events_since_and_limit(live, tmp_path):
    for i in range(5): live_status.event("motion", motion=f"m{i}", status="ok")
    p = paths(tmp_path, live)
    ev = dd.read_events(p, limit=2)
    assert [e["motion"] for e in ev] == ["m3", "m4"]
    assert dd.read_events(p, since_epoch=ev[-1]["epoch"]) == []


def test_llm_usage_reads_database(tmp_path):
    p = paths(tmp_path, tmp_path / "live")
    con = sqlite3.connect(p["usage"])
    con.execute("CREATE TABLE requests (id INTEGER PRIMARY KEY, t REAL, provider TEXT, model TEXT, prompt_tokens INT, "
                "completion_tokens INT, total_tokens INT, estimated INT, latency_s REAL, status TEXT, http_code INT, "
                "reason TEXT, trial TEXT, task TEXT, operation TEXT, pid INT, key_id TEXT)")
    now = time.time()
    con.execute("INSERT INTO requests (t, provider, model, prompt_tokens, completion_tokens, total_tokens, estimated, "
                "latency_s, status, operation, key_id) VALUES (?,?,?,?,?,?,?,?,?,?,?)",
                (now - 10, "groq", "m1", 100, 20, 120, 0, 1.5, "ok", "metatool", "groq#1"))
    con.execute("INSERT INTO requests (t, provider, model, prompt_tokens, completion_tokens, total_tokens, estimated, "
                "latency_s, status, operation, key_id) VALUES (?,?,?,?,?,?,?,?,?,?,?)",
                (now - 5, "groq", "m1", 50, 10, 60, 0, 0.5, "error", "metatool", "groq#1"))
    con.commit(); con.close()
    u = dd.llm_usage(p, now=now)
    assert u["available"] and u["latest"]["status"] == "error" and u["latest"]["key_id"] == "groq#1"
    (row,) = u["by_model"]
    assert (row["requests"], row["errors"], row["total_tokens"]) == (2, 1, 180)


def test_test_reports_counts(tmp_path):
    p = paths(tmp_path, tmp_path / "live")
    rep = {"started": "2026-12-08T00:00:00Z", "duration_s": 3.0,
           "counts": {"PASSED": 2, "FAILED": 1, "SKIPPED": 0, "BLOCKED": 0, "NOT RUN": 0},
           "tests": [{"nodeid": "a", "status": "PASSED"}, {"nodeid": "b", "status": "FAILED"}, {"nodeid": "c", "status": "PASSED"}]}
    json.dump(rep, open(os.path.join(p["logs"], "tests_x.json"), "w"))
    t = dd.test_reports(p)
    r = t["reports"][0]
    assert (r["PASSED"], r["FAILED"], r["total"], r["failed_tests"]) == (2, 1, 3, ["b"])
    assert t["latest_full_run"] is None                      # 3 tests is not a full run


def test_csv_export_neutralises_formulas():
    text = dd.events_csv([{"ts": "t", "title": "=HYPERLINK(1)", "text": "-1+2", "status": "ok"}])
    rows = list(csv.reader(io.StringIO(text)))
    assert rows[1][5] == "'=HYPERLINK(1)" and rows[1][7] == "'-1+2"


def test_http_server_endpoints(live, monkeypatch):
    import orbit_dashboard as od
    from http.server import ThreadingHTTPServer
    live_status.event("call", call={"tool": "go_to", "args": {}}, status="ok", message="m")
    srv = ThreadingHTTPServer(("127.0.0.1", 0), od.Handler)
    th = threading.Thread(target=srv.serve_forever, daemon=True); th.start()
    base = f"http://127.0.0.1:{srv.server_address[1]}"
    try:
        page = urllib.request.urlopen(base + "/").read().decode()
        assert "ORBIT ROS" in page and "/api/snapshot" in page
        snap = json.loads(urllib.request.urlopen(base + "/api/snapshot?events=50").read())
        for k in ("webots", "status", "processes", "events", "experiment", "llm", "tests", "manipulation"):
            assert k in snap
        assert snap["events"][-1]["title"] == "go_to()"
        r = urllib.request.urlopen(base + "/export/events.csv")
        assert r.headers["Content-Disposition"].startswith("attachment") and b"go_to()" in r.read()
        assert "experiment" in json.loads(urllib.request.urlopen(base + "/export/summary.json").read())
        with pytest.raises(urllib.error.HTTPError):
            urllib.request.urlopen(base + "/nope")
    finally:
        srv.shutdown(); srv.server_close()
