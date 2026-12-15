"""Automatic visual evidence from real ORBIT runs: maps, charts, annotated camera frames and test-result cards.

Everything is drawn from data the system recorded while it ran; nothing is assumed, estimated or illustrated:
  - logs/live/events.jsonl (orbit_ros/live_status.py): every MCP call with its result and wall time, every motion with
    the Supervisor-measured pose, the planned A* routes, replans with their reason, grasp/approach retries, planner events
    and experiment cycles. Each event carries its run id (<UTC start>_<component>_<pid>);
  - logs/live/experiments/<id>.json: the cycle results a stress test reported;
  - logs/tests_*.json: the pytest reports (orbit_ros/test_report.py);
  - the NAO camera frame and the YOLO detections of a detect_objects call (saved by annotate_detection at call time).
Navigation maps reuse tools/evidence/nav_maps.py (house drawn from house.py, planned route vs measured path, replans,
obstacles, metrics); this module only adapts the live events to it and adds the run-level charts.

Output (never overwrites another run's evidence; a run's own folder is refreshed when it is generated again):
  graphs/runs/<run id>/            index.json + INDEX.md, calls_timeline.png, experiment_<id>.png, manipulation.png,
                                   navigation maps (graphs/navigation/<run>/NN_<tool>.png), trajectories, metrics.csv,
                                   events.jsonl (the run's own events, the source of every figure)
  screenshots/03_Robot_Execution/camera_<run id>/   <time>_detect.png (raw NAO frame) + <time>_detect_annotated.png + .json
  graphs/tests/<report>.png        PASS / FAIL / SKIPPED / BLOCKED / NOT RUN card of one pytest report
  screenshots/06_Benchmark_Results/thesis_selected/   thesis copies (--thesis), at the resolution they were made (run charts and
                                   cards 200 dpi), listed in FIGURE_INDEX.md with their sources

Triggers: a process that drove the robot generates its run at exit (live_status registers it; detached, so the robot
process is not delayed); Experiment.finish() generates at once; detect_objects saves its frame when
ORBIT_AUTO_EVIDENCE is not 0; the pytest plugin draws the card of every report. Manual:

    python -m orbit_ros.auto_evidence --list
    python -m orbit_ros.auto_evidence --run <run id>          (or --latest)
    python -m orbit_ros.auto_evidence --tests logs/tests_<stamp>_<pid>.json
    python -m orbit_ros.auto_evidence --thesis graphs/runs/<run>/manipulation.png [...]
"""
from __future__ import annotations

import argparse, glob, json, os, shutil, sys, time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
GRAPHS = os.path.join(ROOT, "graphs")
THESIS_FIGURES = os.path.join(ROOT, "screenshots", "06_Benchmark_Results", "thesis_selected")   # central image folder (was Final_Report/figures until 9 Dec)
OK, BAD, WARN, GREY, BLUE = "#188038", "#d93025", "#f29900", "#9aa0a6", "#1a73e8"
STATUS_COLOUR = {"ok": OK, "failed": BAD, "error": BAD, "rejected": WARN, "vetoed": WARN, "cancelled": GREY}


def enabled():
    return os.environ.get("ORBIT_AUTO_EVIDENCE", "1").strip() != "0"


def _plt():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"font.size": 10, "axes.titlesize": 11, "axes.labelsize": 10, "legend.fontsize": 9,
                         "axes.spines.top": False, "axes.spines.right": False, "axes.grid": True, "grid.alpha": 0.25,
                         "figure.dpi": 100, "savefig.dpi": 200})
    return plt


def _rel(p):
    try: return os.path.relpath(p, ROOT).replace("\\", "/")
    except ValueError: return os.path.abspath(p).replace("\\", "/")          # another drive (Windows)


def _save(fig, path, source, layout=True):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    fig.text(0.01, 0.005, "data: " + source, fontsize=7, color="#5f6368")
    if layout: fig.tight_layout(rect=(0, 0.03, 1, 1))
    fig.savefig(path, bbox_inches="tight", pad_inches=0.12)    # the bottom data line must not touch the edge
    import matplotlib.pyplot as plt
    plt.close(fig)
    return path


# ------------------------------------------------------------------------------------------------------- run events
def _live_dir(live=None):
    return live or os.environ.get("ORBIT_LIVE_DIR") or os.path.join(ROOT, "logs", "live")


def _event_files(live):
    files = sorted(glob.glob(os.path.join(live, "events_*.jsonl")))       # rotated, oldest first
    cur = os.path.join(live, "events.jsonl")
    return files + ([cur] if os.path.exists(cur) else [])


def run_key(e):
    """The run an event belongs to: its run id, or (events written before run ids existed) component + pid."""
    return e.get("run") or f"pid_{e.get('component')}_{e.get('pid')}"


def read_runs(live=None):
    """{run id: [events]} from every events file (oldest first)."""
    runs = {}
    for f in _event_files(_live_dir(live)):
        with open(f, encoding="utf-8", errors="replace") as fh:
            for line in fh:
                try: e = json.loads(line)
                except ValueError: continue
                runs.setdefault(run_key(e), []).append(e)
    return runs


def list_runs(live=None):
    out = []
    for rid, ev in read_runs(live).items():
        calls = [e for e in ev if e.get("kind") == "call"]
        out.append({"run": rid, "component": ev[0].get("component"), "pid": ev[0].get("pid"), "first": ev[0].get("ts"),
                    "last": ev[-1].get("ts"), "events": len(ev), "calls": len(calls),
                    "motions": sum(e.get("kind") == "motion" for e in ev)})
    return sorted(out, key=lambda r: r["first"] or "")


def _safe_run(rid):
    return "".join(c if c.isalnum() or c in "._-" else "_" for c in rid)


def _run_dir(rid, root=GRAPHS):
    return os.path.join(root, "runs", _safe_run(rid))


def _camera_dir(rid, root=GRAPHS):
    """NAO camera frames are screenshots: they go to the central folder (screenshots/03_Robot_Execution/camera_<run>/);
    a caller-chosen root (tests, exports) keeps them under <root>/runs/<run>/camera/."""
    if os.path.abspath(root) == os.path.abspath(GRAPHS):
        return os.path.join(ROOT, "screenshots", "03_Robot_Execution", f"camera_{_safe_run(rid)}")
    return os.path.join(_run_dir(rid, root), "camera")


def _as_session_log(events, path):
    """The run's events in the session-log format tools/evidence/nav_maps.py reads ("event", "t")."""
    with open(path, "w", encoding="utf-8") as fh:
        for e in events:
            rec = {k: v for k, v in e.items() if k not in ("kind", "epoch", "ts")}
            rec.update(event=e.get("kind"), t=e.get("epoch"))
            fh.write(json.dumps(rec, default=str) + "\n")
    return path


# ---------------------------------------------------------------------------------------------------- run figures
def calls_timeline(events, path, title):
    calls = [e for e in events if e.get("kind") == "call" and isinstance(e.get("wall_s"), (int, float))]
    if not calls: return None
    plt = _plt()
    t0 = min(float(e["epoch"]) - float(e["wall_s"]) for e in calls)
    fig, ax = plt.subplots(figsize=(10, max(2.6, 0.32 * len(calls) + 1.4)))
    for i, e in enumerate(calls):
        start = float(e["epoch"]) - float(e["wall_s"]) - t0
        st = str(e.get("status"))
        ax.barh(i, max(float(e["wall_s"]), 0.2), left=start, color=STATUS_COLOUR.get(st, GREY), height=0.7)
        tool = (e.get("call") or {}).get("tool")
        ax.text(start + float(e["wall_s"]) + 1, i, f"{tool}  [{st}]  {e['wall_s']:.1f} s", va="center", fontsize=8)
    ax.set_yticks([]); ax.invert_yaxis()
    ax.set_xlabel("time since the first call started (s, wall clock)")
    counts = {}
    for e in calls: counts[e.get("status")] = counts.get(e.get("status"), 0) + 1
    ax.set_title(f"{title}\nMCP tool calls: {len(calls)} ({', '.join(f'{k} {v}' for k, v in sorted(counts.items(), key=str))})")
    from matplotlib.patches import Patch
    ax.legend(handles=[Patch(color=c, label=s) for s, c in STATUS_COLOUR.items() if s in counts],
              loc="lower right")
    ax.set_xlim(0, max(float(e["epoch"]) - t0 for e in calls) * 1.25 + 5)
    return _save(fig, path, "MCP call events (status, wall time) of this run")


def experiment_chart(exp, path):
    cycles = exp.get("cycles") or []
    if not cycles: return None
    plt = _plt()
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(11, 4.2), gridspec_kw={"width_ratios": [1, 1.6]})
    groups = exp.get("groups") or {}
    names = list(groups) or ["all"]
    passed = [groups[g]["passed"] for g in names] if groups else [exp.get("passed", 0)]
    failed = [groups[g]["failed"] for g in names] if groups else [exp.get("failed", 0)]
    a1.bar(names, passed, color=OK, label="passed")
    a1.bar(names, failed, bottom=passed, color=BAD, label="failed")
    for i, (p, f) in enumerate(zip(passed, failed)):
        a1.text(i, p + f + 0.05, f"{p}/{p + f}", ha="center", va="bottom", fontsize=10, fontweight="bold")
    a1.set_ylabel("cycles"); a1.set_title("Result per group"); a1.legend()
    a1.set_ylim(0, max(p + f for p, f in zip(passed, failed)) * 1.25 + 0.5)
    rate, ok = [], 0
    for k, c in enumerate(cycles, 1):
        ok += bool(c.get("ok")); rate.append(100.0 * ok / k)
    xs = list(range(1, len(cycles) + 1))
    a2.plot(xs, rate, color=BLUE, lw=1.5, label="cumulative success rate")
    a2.scatter(xs, rate, c=[OK if c.get("ok") else BAD for c in cycles], s=40, zorder=3)
    a2.set_ylim(-5, 105); a2.set_xlabel("cycle"); a2.set_ylabel("success rate (%)")
    a2.set_title("Cycles in order (green passed, red failed)")
    fig.suptitle(f"{exp.get('title')}  —  {exp.get('passed')}/{exp.get('done')} passed"
                 + (f" of {exp['planned']} planned" if exp.get("planned") else "") + f"  [{exp.get('status')}]")
    return _save(fig, path, f"logs/live/experiments/{exp.get('id')}.json (cycles reported by the experiment script)")


MANIP = ("transfer_chocolate_box", "return_chocolate_box", "test_grasp")


def manipulation_chart(events, path, title):
    rows = []
    for e in events:
        c = e.get("call") or {}
        if e.get("kind") != "call" or c.get("tool") not in MANIP: continue
        d = e.get("data") if isinstance(e.get("data"), dict) else {}
        rows.append((c.get("tool"), e.get("status"), d.get("placement_error_m"), d.get("lift_m"), e.get("ts")))
    if not rows: return None
    plt = _plt()
    fig, ax = plt.subplots(figsize=(10, 4.2))
    xs = list(range(1, len(rows) + 1))
    for x, (tool, st, err, lift, _ts) in zip(xs, rows):
        colour = STATUS_COLOUR.get(st, GREY)
        if err is not None:
            ax.bar(x, err * 1000, color=colour); ax.text(x, err * 1000 + 0.3, f"{err * 1000:.1f} mm", ha="center", fontsize=8)
        elif lift is not None:
            ax.bar(x, lift * 100, color=colour, hatch="//", edgecolor="white")
            ax.text(x, max(lift * 100, 0) + 0.3, f"lift {lift * 100:.1f} cm", ha="center", fontsize=8)
        else:
            ax.text(x, 0.3, "not\nmeasured", ha="center", fontsize=7, color="#5f6368")
    ax.set_xticks(xs)
    ax.set_xticklabels([f"{t.replace('_chocolate_box', '')}\n{st}" for t, st, *_ in rows], fontsize=8.5)
    for lab, (_t, st, *_r) in zip(ax.get_xticklabels(), rows): lab.set_color(STATUS_COLOUR.get(st, GREY))
    ax.set_ylabel("placement error (mm) / lift (cm, hatched)")
    ax.axhline(0, color="black", lw=0.8)
    ax.set_title(f"{title}\nGrasp, transfer and return results as measured by the Supervisor (n = {len(rows)})")
    ax.set_ylim(min(-3, ax.get_ylim()[0]), ax.get_ylim()[1] + 1.5)
    return _save(fig, path, "call results (placement_error_m, lift_m) of this run")


GENERATION_LOCK_WAIT_S, GENERATION_LOCK_STALE_S = 300, 900


def generate_run(rid, live=None, root=GRAPHS, note=""):
    """All figures of one run into graphs/runs/<run id>/ (refreshed if generated again; other runs untouched).
    Generations of the same run take turns (lock file `.generating` in its folder): live 8 Dec, Experiment.finish and the
    process-exit hook of transfer_matrix_live started two generators within a second; they shared one temporary folder
    and the index listed two navigation maps that were no longer on disk."""
    runs = read_runs(live)
    events = runs.get(rid)
    if not events: raise ValueError(f"no events for run {rid!r} in {_live_dir(live)}")
    out = _run_dir(rid, root)
    os.makedirs(out, exist_ok=True)
    lock = os.path.join(out, ".generating")
    t0 = time.time()
    while True:
        try:
            fd = os.open(lock, os.O_CREAT | os.O_EXCL | os.O_WRONLY); os.write(fd, str(os.getpid()).encode()); os.close(fd)
            break
        except FileExistsError:
            try:
                if time.time() - os.path.getmtime(lock) > GENERATION_LOCK_STALE_S: os.remove(lock); continue
            except OSError:
                continue
            if time.time() - t0 > GENERATION_LOCK_WAIT_S:
                raise TimeoutError(f"another generation of run {rid} holds {lock}")
            time.sleep(0.5)
    try:
        return _generate_run(rid, events, live, out, note)
    finally:
        try: os.remove(lock)
        except OSError: pass


def _generate_run(rid, events, live, out, note):
    src = _as_session_log(events, os.path.join(out, "events.jsonl"))
    comp = events[0].get("component")
    title = f"{comp}  (run {rid}, {events[0].get('ts', '')[:19]} - {events[-1].get('ts', '')[11:19]} UTC)"
    figures = []

    def add(path, kind, desc):                                # only files that really exist are indexed
        if path and os.path.isfile(path): figures.append({"file": _rel(path), "kind": kind, "description": desc})
        elif path: figures.append({"file": None, "kind": kind, "error": f"not written: {_rel(path)}"})

    add(calls_timeline(events, os.path.join(out, "calls_timeline.png"), title), "timeline",
        "every MCP tool call of the run: start, duration and returned status")
    add(manipulation_chart(events, os.path.join(out, "manipulation.png"), title), "manipulation",
        "measured placement error / lift of each grasp, transfer and return call")
    exp_ids = sorted({e.get("id") for e in events if e.get("kind") == "experiment" and e.get("id")})
    for xid in exp_ids:
        f = os.path.join(_live_dir(live), "experiments", f"{xid}.json")
        try:
            with open(f, encoding="utf-8") as fh: exp = json.load(fh)
        except (OSError, ValueError):
            continue
        add(experiment_chart(exp, os.path.join(out, f"experiment_{xid}.png")), "experiment",
            f"cycles of experiment {xid} as reported by its script")
    nav_rows = []
    try:
        sys.path.insert(0, ROOT)
        from tools.evidence import nav_maps
        import tempfile
        tmp = tempfile.mkdtemp(prefix="_nav_", dir=out)            # this generation's own temporary folder
        nav_rows, written = nav_maps.process(src, tmp, min_motions=3)
        sid = os.path.splitext(os.path.basename(src))[0]
        moved = []
        for sub, dest in (("graphs/navigation", "navigation"), ("graphs/cleaning", "coverage"), ("datasets/trajectories", "trajectories")):
            here = os.path.join(tmp, *sub.split("/"), sid)
            if os.path.isdir(here):
                target = os.path.join(out, dest)
                shutil.rmtree(target, ignore_errors=True)                     # this run's own earlier generation
                # On Windows a file still held open (e.g. by a virus scanner) can keep the old folder: shutil.move would
                # then nest the new one inside it and the index would name files that are not there. Merge instead.
                shutil.copytree(here, target, dirs_exist_ok=True)
        shutil.rmtree(tmp, ignore_errors=True)
        for p in written:
            q = p.replace("\\", "/")
            for sub, dest in (("graphs/navigation/", "navigation/"), ("graphs/cleaning/", "coverage/")):
                if sub + sid + "/" in q: q = os.path.join(out, dest + q.split(sub + sid + "/", 1)[1])
            moved.append(q)
        written = moved
        for p in written:
            add(p, "navigation" if "/navigation/" in p.replace("\\", "/") else "coverage",
                "planned A* route (blue) vs Supervisor-measured path (green), replans and obstacles, on the house map")
    except Exception as exc:                                  # a map problem must not lose the other figures
        figures.append({"file": None, "kind": "navigation", "error": f"{type(exc).__name__}: {exc}"})
    frames = glob.glob(os.path.join(out, "camera", "*_annotated.png"))          # earlier runs and caller-chosen roots
    if os.path.abspath(os.path.dirname(os.path.dirname(out))) == os.path.abspath(GRAPHS):
        frames += glob.glob(os.path.join(_camera_dir(rid), "*_annotated.png"))   # central screenshot folder
    for p in sorted(frames):
        add(p, "camera", "NAO camera frame with the detections of that call (YOLO: box, label, confidence; box colour: "
                         "blob, colour, pixel area)")
    index = {"run": rid, "component": comp, "pid": events[0].get("pid"), "first_event_utc": events[0].get("ts"),
             "last_event_utc": events[-1].get("ts"), "events": len(events),
             "calls": sum(e.get("kind") == "call" for e in events),
             "calls_by_status": _count(e.get("status") for e in events if e.get("kind") == "call"),
             "motions": sum(e.get("kind") == "motion" for e in events), "navigation_segments": len(nav_rows),
             "experiments": exp_ids, "figures": figures, "generated_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
             "trigger": note, "source": _rel(src)}
    with open(os.path.join(out, "index.json"), "w", encoding="utf-8") as fh: json.dump(index, fh, indent=1, default=str)
    with open(os.path.join(out, "INDEX.md"), "w", encoding="utf-8") as fh:
        fh.write(f"# Evidence of run {rid}\n\n{comp}, {index['first_event_utc']} to {index['last_event_utc']} (UTC); "
                 f"{index['calls']} calls {index['calls_by_status']}, {index['motions']} motions.\n"
                 f"Source of every figure: `events.jsonl` in this folder (copied from logs/live).\n\n")
        for f in figures:
            fh.write(f"- `{f['file']}` ({f['kind']}): {f.get('description') or f.get('error')}\n")
    return index


def _count(values):
    out = {}
    for v in values: out[str(v)] = out.get(str(v), 0) + 1
    return out


# -------------------------------------------------------------------------------------------- camera annotations
def annotate_detection(png, data, run=None, root=GRAPHS, when=None, tag="detect"):
    """Save the NAO frame and a copy with the detections drawn (box, label, confidence) + a JSON sidecar. Values are the
    detector's own output; nothing is added. Colour-segmentation blobs (no label/confidence) are drawn with their colour
    and pixel area. `tag` names the files (<stamp>_<tag>.png). Returns the annotated path or None."""
    if not enabled() or not png: return None
    try:
        from PIL import Image, ImageDraw, ImageFont
        import io
        if run is None:
            from orbit_ros import live_status
            run = live_status.run_id()
        cam = _camera_dir(run, root)
        os.makedirs(cam, exist_ok=True)
        stamp = when or time.strftime("%Y%m%dT%H%M%S", time.gmtime()) + f"{int(time.time() % 1 * 1000):03d}Z"
        raw = os.path.join(cam, f"{stamp}_{tag}.png")
        with open(raw, "wb") as fh: fh.write(png)
        img = Image.open(io.BytesIO(png)).convert("RGB")
        scale = max(1, 640 // max(1, img.width))                          # small camera frames are enlarged for reading
        if scale > 1: img = img.resize((img.width * scale, img.height * scale), Image.NEAREST)
        draw = ImageDraw.Draw(img)
        try: font = ImageFont.truetype("arial.ttf", 14)
        except OSError: font = ImageFont.load_default()
        dets = (data or {}).get("detections") or []
        for d in dets:
            x0, y0, x1, y1 = [v * scale for v in d["bbox_xyxy"]]
            draw.rectangle([x0, y0, x1, y1], outline=(255, 210, 0), width=3)
            label = (f"{d['label']} {d['confidence']:.2f}" if "label" in d
                     else f"{d.get('colour', '?')} {d.get('pixel_area', '')} px")
            tb = draw.textbbox((x0, y0), label, font=font)
            ty = y0 - (tb[3] - tb[1]) - 4 if y0 > 20 else y1 + 2
            draw.rectangle([x0, ty, x0 + tb[2] - tb[0] + 6, ty + tb[3] - tb[1] + 4], fill=(0, 0, 0))
            draw.text((x0 + 3, ty + 1), label, fill=(255, 210, 0), font=font)
        footer = f"{len(dets)} detection(s), {(data or {}).get('model') or (data or {}).get('method')}, {stamp} UTC"
        draw.rectangle([0, img.height - 20, img.width, img.height], fill=(0, 0, 0))
        draw.text((4, img.height - 18), footer, fill=(255, 255, 255), font=font)
        out = os.path.join(cam, f"{stamp}_{tag}_annotated.png")
        img.save(out)
        with open(os.path.join(cam, f"{stamp}_{tag}.json"), "w", encoding="utf-8") as fh:
            json.dump({"run": run, "raw": os.path.basename(raw), "annotated": os.path.basename(out), "scale": scale,
                       **(data or {})}, fh, indent=1)
        return out
    except Exception as exc:
        print(f"[auto_evidence] detection frame not saved: {type(exc).__name__}: {exc}", file=sys.stderr)
        return None


# -------------------------------------------------------------------------------------------------- test reports
def test_report_card(report_path, root=GRAPHS):
    """A results card for one pytest report: the five counts as labelled tiles, the selection, the failed tests."""
    with open(report_path, encoding="utf-8") as fh: rep = json.load(fh)
    c = rep.get("counts") or {}
    try:
        from orbit_ros.nao.regression import selects_whole_suite
        whole = selects_whole_suite(rep.get("args"))
    except Exception:
        whole = None
    plt = _plt()
    fig = plt.figure(figsize=(10, 4.6))
    keys = [("PASSED", OK), ("FAILED", BAD), ("SKIPPED", WARN), ("BLOCKED", BAD), ("NOT RUN", GREY)]
    total = sum(int(c.get(k, 0)) for k, _ in keys)
    for i, (k, col) in enumerate(keys):
        ax = fig.add_axes([0.03 + i * 0.19, 0.52, 0.17, 0.3]); ax.axis("off")
        v = int(c.get(k, 0))
        ax.add_patch(plt.Rectangle((0, 0), 1, 1, color=col if v else "#e8eaed", alpha=0.18 if v else 1, transform=ax.transAxes))
        ax.text(0.5, 0.62, str(v), ha="center", va="center", fontsize=26, fontweight="bold", color=col if v else "#3c4043")
        ax.text(0.5, 0.2, k, ha="center", va="center", fontsize=11, fontweight="bold", color="#3c4043")
    verdict = "PASS" if total and not c.get("FAILED") and not c.get("BLOCKED") else "FAIL"
    scope = "whole suite" if whole else ("PARTIAL selection" if whole is False else "scope unknown")
    fig.text(0.03, 0.9, f"Regression test report: {verdict}   ({total} tests, {scope})", fontsize=15, fontweight="bold",
             color=OK if verdict == "PASS" else BAD)
    fig.text(0.03, 0.44, f"started {rep.get('started')}   duration {rep.get('duration_s')} s   "
                         f"python {rep.get('python', '')[:6]}   platform {rep.get('platform', '')}", fontsize=9)
    fig.text(0.03, 0.38, "pytest " + " ".join(str(a) for a in (rep.get("args") or [])), fontsize=9, family="monospace")
    bad = [t for t in rep.get("tests", []) if isinstance(t, dict) and t.get("status") in ("FAILED", "BLOCKED")]
    lines = [f"{t['status']}: {t.get('nodeid')}" for t in bad[:8]] + ([f"... and {len(bad) - 8} more"] if len(bad) > 8 else [])
    fig.text(0.03, 0.31, "\n".join(lines) if lines else "no failed or blocked test", fontsize=8.5, va="top",
             color=BAD if lines else "#3c4043", family="monospace")
    name = os.path.splitext(os.path.basename(report_path))[0]
    return _save(fig, os.path.join(root, "tests", name + ".png"), _rel(report_path), layout=False)


# --------------------------------------------------------------------------------------------------------- thesis
def thesis_copy(paths, dest=THESIS_FIGURES):
    """Copy figures for the thesis (no overwrite: an existing name gets _2, _3 ...) and list them with their source."""
    os.makedirs(dest, exist_ok=True)
    rows = []
    for p in paths:
        base, ext = os.path.splitext(os.path.basename(p))
        parts = os.path.abspath(p).replace("\\", "/").split("/")
        run = parts[parts.index("runs") + 1] if "runs" in parts[:-2] else ""
        name = f"{run}__{base}{ext}" if run else base + ext
        target, n = os.path.join(dest, name), 2
        while os.path.exists(target):
            target = os.path.join(dest, f"{os.path.splitext(name)[0]}_{n}{ext}"); n += 1
        shutil.copy2(p, target)
        rows.append((os.path.basename(target), _rel(p)))
    with open(os.path.join(dest, "FIGURE_INDEX.md"), "a", encoding="utf-8") as fh:
        for name, src in rows:
            fh.write(f"- `{name}` <- `{src}` (copied {time.strftime('%Y-%m-%d %H:%M UTC', time.gmtime())}; real data)\n")
    return rows


def main(argv=None):
    ap = argparse.ArgumentParser(description="ORBIT automatic evidence (real recorded data only)")
    ap.add_argument("--run", action="append"); ap.add_argument("--latest", action="store_true"); ap.add_argument("--list", action="store_true")
    ap.add_argument("--all", action="store_true", help="every run with robot calls")
    ap.add_argument("--live-dir"); ap.add_argument("--out", default=GRAPHS); ap.add_argument("--note", default="manual")
    ap.add_argument("--tests", nargs="*"); ap.add_argument("--thesis", nargs="*")
    a = ap.parse_args(argv)
    if a.note.startswith("exit") or a.note.startswith("experiment"):
        time.sleep(1.0)                                        # let the robot process flush its last events
    if a.list:
        for r in list_runs(a.live_dir): print(json.dumps(r))
    runs = []
    if a.run: runs = list(a.run)
    if a.latest or a.all:
        rows = [r for r in list_runs(a.live_dir) if r["calls"]]
        runs += [r["run"] for r in (rows if a.all else rows[-1:])]
    for rid in runs:
        idx = generate_run(rid, a.live_dir, a.out, a.note)
        print(json.dumps({"run": rid, "figures": [f["file"] for f in idx["figures"]]}), flush=True)
    for t in a.tests or []:
        print(test_report_card(t, a.out), flush=True)
    if a.thesis:
        for name, src in thesis_copy(a.thesis): print(f"{src} -> {_rel(THESIS_FIGURES)}/{name}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
