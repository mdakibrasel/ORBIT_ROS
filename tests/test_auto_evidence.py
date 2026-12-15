"""Automatic evidence generation (orbit_ros/auto_evidence.py) on small fixture logs in temporary folders.
These are test fixtures, not experiment evidence; nothing is written to graphs/ or Final_Report/."""
import io, json, os

import pytest

from orbit_ros import auto_evidence as ae


def _ev(live, rows):
    os.makedirs(live, exist_ok=True)
    with open(os.path.join(live, "events.jsonl"), "w", encoding="utf-8") as fh:
        for r in rows: fh.write(json.dumps(r) + "\n")


def _run_rows(run="R1", t0=1000.0):
    pose = lambda x, y: {"x": x, "y": y, "yaw_deg": 0.0, "fallen": False, "room": "living_room"}
    rows = [{"ts": "2026-12-08T01:00:00.000Z", "epoch": t0, "pid": 1, "component": "fixture", "run": run, "kind": "load_scene",
             "scene": "living_room", "pose": pose(5.4, 3.4)},
            {"ts": "2026-12-08T01:00:01.000Z", "epoch": t0 + 1, "pid": 1, "component": "fixture", "run": run, "kind": "route",
             "target": {"label": "(3.0, 3.0)", "x": 3.0, "y": 3.0}, "route": [[5.4, 3.4], [3.0, 3.0]], "replans": 0}]
    for k in range(4):
        rows.append({"ts": "2026-12-08T01:00:02.000Z", "epoch": t0 + 2 + k, "pid": 1, "component": "fixture", "run": run,
                     "kind": "motion", "motion": "forward", "status": "ok", "pose": pose(5.4 - 0.6 * (k + 1), 3.35)})
    rows.append({"ts": "2026-12-08T01:00:09.000Z", "epoch": t0 + 9, "pid": 1, "component": "fixture", "run": run, "kind": "call",
                 "call": {"tool": "go_to", "args": {"x": 3.0, "y": 3.0}}, "status": "ok", "message": "arrived", "wall_s": 8.0,
                 "data": None})
    rows.append({"ts": "2026-12-08T01:00:30.000Z", "epoch": t0 + 30, "pid": 1, "component": "fixture", "run": run, "kind": "call",
                 "call": {"tool": "transfer_chocolate_box", "args": {"colour": "red"}}, "status": "failed",
                 "message": "no opposing contacts", "wall_s": 20.0, "data": {"placement_error_m": None}})
    rows.append({"ts": "2026-12-08T01:00:40.000Z", "epoch": t0 + 40, "pid": 1, "component": "fixture", "run": run, "kind": "call",
                 "call": {"tool": "transfer_chocolate_box", "args": {"colour": "red"}}, "status": "ok",
                 "message": "placed", "wall_s": 9.0, "data": {"placement_error_m": 0.0024}})
    return rows


def test_runs_are_grouped_by_run_id_and_old_events_by_pid(tmp_path):
    live = tmp_path / "live"
    old = {"ts": "2026-12-08T00:00:00Z", "epoch": 1.0, "pid": 7, "component": "old", "kind": "call",
           "call": {"tool": "get_pose"}, "status": "ok", "wall_s": 0.1}
    _ev(live, _run_rows("R1") + _run_rows("R2", 2000.0) + [old])
    runs = ae.read_runs(str(live))
    assert set(runs) == {"R1", "R2", "pid_old_7"}
    rows = {r["run"]: r for r in ae.list_runs(str(live))}
    assert rows["R1"]["calls"] == 3 and rows["R1"]["motions"] == 4


def test_generate_run_draws_only_from_the_run_and_keeps_other_runs(tmp_path):
    live, out = tmp_path / "live", tmp_path / "graphs"
    _ev(live, _run_rows("R1") + _run_rows("R2", 2000.0))
    other = out / "runs" / "R2" / "keep.txt"
    other.parent.mkdir(parents=True); other.write_text("earlier evidence")
    idx = ae.generate_run("R1", str(live), str(out), note="test")
    kinds = {f["kind"] for f in idx["figures"] if f.get("file")}
    assert {"timeline", "manipulation", "navigation"} <= kinds
    assert idx["calls"] == 3 and idx["calls_by_status"] == {"ok": 2, "failed": 1}
    copied = [json.loads(l) for l in open(out / "runs" / "R1" / "events.jsonl", encoding="utf-8")]
    assert len(copied) == len(_run_rows()) and all(r["run"] == "R1" for r in copied)
    assert other.read_text() == "earlier evidence"                    # another run's folder is untouched
    assert (out / "runs" / "R1" / "navigation").is_dir() and (out / "runs" / "R1" / "INDEX.md").exists()
    nav = json.load(open(next((out / "runs" / "R1" / "trajectories").glob("*.json")), encoding="utf-8"))
    assert nav["metrics"]["status"] == "ok" and nav["metrics"]["motions"] == 4


def test_concurrent_generations_of_one_run_take_turns_and_index_only_real_files(tmp_path):
    # live 8 Dec: Experiment.finish and the exit hook started two generators within a second; the index then listed
    # navigation maps that were not on disk
    import threading
    live, out = tmp_path / "live", tmp_path / "graphs"
    _ev(live, _run_rows("R1"))
    results, errors = [], []
    def gen():
        try: results.append(ae.generate_run("R1", str(live), str(out), note="race"))
        except Exception as exc: errors.append(exc)
    threads = [threading.Thread(target=gen) for _ in range(3)]
    for t in threads: t.start()
    for t in threads: t.join()
    assert not errors and len(results) == 3
    final = json.load(open(out / "runs" / "R1" / "index.json", encoding="utf-8"))
    files = [f["file"] for f in final["figures"] if f.get("file")]
    assert any("/navigation/" in f for f in files), [f for f in final["figures"] if f.get("error")]
    root = os.path.dirname(os.path.dirname(os.path.abspath(ae.__file__)))
    for f in files:
        assert os.path.isfile(f if os.path.isabs(f) else os.path.join(root, f)), f
    assert not (out / "runs" / "R1" / ".generating").exists()
    assert not [p for p in (out / "runs" / "R1").iterdir() if p.name.startswith("_nav")]


def test_unknown_run_is_an_error_not_an_empty_figure(tmp_path):
    _ev(tmp_path / "live", _run_rows("R1"))
    with pytest.raises(ValueError):
        ae.generate_run("nope", str(tmp_path / "live"), str(tmp_path / "graphs"))


def test_experiment_chart_uses_reported_cycles(tmp_path):
    exp = {"id": "e1", "title": "fixture", "status": "finished", "planned": 3, "done": 3, "passed": 2, "failed": 1,
           "groups": {"A": {"done": 2, "passed": 2, "failed": 0}, "B": {"done": 1, "passed": 0, "failed": 1}},
           "cycles": [{"ok": True}, {"ok": False}, {"ok": True}]}
    p = ae.experiment_chart(exp, str(tmp_path / "e.png"))
    assert p and os.path.getsize(p) > 1000
    assert ae.experiment_chart({**exp, "cycles": []}, str(tmp_path / "none.png")) is None


def test_detection_annotation_keeps_the_detector_values(tmp_path, monkeypatch):
    monkeypatch.setenv("ORBIT_AUTO_EVIDENCE", "1")
    from PIL import Image
    buf = io.BytesIO(); Image.new("RGB", (160, 120), (40, 40, 40)).save(buf, "PNG")
    data = {"model": "yolov8n", "image_width": 160, "image_height": 120,
            "detections": [{"label": "tv", "confidence": 0.8751, "bbox_xyxy": [10.0, 20.0, 90.0, 80.0]}]}
    out = ae.annotate_detection(buf.getvalue(), data, run="R9", root=str(tmp_path), when="T1")
    assert out and os.path.exists(out)
    side = json.load(open(tmp_path / "runs" / "R9" / "camera" / "T1_detect.json", encoding="utf-8"))
    assert side["detections"] == data["detections"] and side["scale"] == 4
    assert open(tmp_path / "runs" / "R9" / "camera" / "T1_detect.png", "rb").read() == buf.getvalue()   # raw frame unchanged
    img = Image.open(out)
    assert img.size == (640, 480) and img.getpixel((40, 120))[:3] == (255, 210, 0)                        # box edge drawn


def test_colour_blob_frame_is_saved_under_its_tag_with_the_context(tmp_path, monkeypatch):
    monkeypatch.setenv("ORBIT_AUTO_EVIDENCE", "1")
    from PIL import Image
    buf = io.BytesIO(); Image.new("RGB", (640, 480), (40, 40, 40)).save(buf, "PNG")
    data = {"method": "colour segmentation", "image_width": 640, "image_height": 480,
            "detections": [{"colour": "red", "bbox_xyxy": [500, 300, 530, 320], "pixel_area": 420, "fill_ratio": 0.9}],
            "context": {"tool": "choose_box_colour", "considered": [{"rejected": "bearing"}]}}
    out = ae.annotate_detection(buf.getvalue(), data, run="R7", root=str(tmp_path), when="T2", tag="boxcolour_failed")
    assert out.endswith("T2_boxcolour_failed_annotated.png")
    side = json.load(open(tmp_path / "runs" / "R7" / "camera" / "T2_boxcolour_failed.json", encoding="utf-8"))
    assert side["context"]["considered"] == [{"rejected": "bearing"}] and side["detections"] == data["detections"]
    assert Image.open(out).getpixel((500, 310))[:3] == (255, 210, 0)


def test_detection_annotation_off_writes_nothing(tmp_path, monkeypatch):
    monkeypatch.setenv("ORBIT_AUTO_EVIDENCE", "0")
    assert ae.annotate_detection(b"x", {}, run="R", root=str(tmp_path)) is None
    assert not (tmp_path / "runs").exists()


def test_test_report_card_labels_failures(tmp_path):
    rep = {"started": "2026-12-08T00:00:00Z", "duration_s": 1.0, "args": ["tests/nao"],
           "counts": {"PASSED": 3, "FAILED": 1, "SKIPPED": 0, "BLOCKED": 0, "NOT RUN": 0},
           "tests": [{"nodeid": "tests/nao/test_x.py::test_bad", "status": "FAILED"}]}
    f = tmp_path / "tests_x.json"; f.write_text(json.dumps(rep))
    p = ae.test_report_card(str(f), root=str(tmp_path))
    assert p.endswith(os.path.join("tests", "tests_x.png")) and os.path.getsize(p) > 1000


def test_thesis_copy_never_overwrites(tmp_path):
    src = tmp_path / "a.png"; src.write_bytes(b"one")
    dest = tmp_path / "fig"
    ae.thesis_copy([str(src)], str(dest))
    src.write_bytes(b"two")
    ae.thesis_copy([str(src)], str(dest))
    assert (dest / "a.png").read_bytes() == b"one" and (dest / "a_2.png").read_bytes() == b"two"
    assert (dest / "FIGURE_INDEX.md").read_text(encoding="utf-8").count("<-") == 2
