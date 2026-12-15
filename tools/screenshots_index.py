"""Write screenshots/README.md: the index of the central screenshot folder, built only from recorded information.

For every image: UTC time (from its name), what it shows, the outcome it documents, where it came from and whether a
thesis figure is the same picture. The text comes from, in this order: the image's JSON sidecar (metadata/<category>/,
written at capture time), the curated evidence index (evidence/EVIDENCE_INDEX.md), the experiment sidecars next to
experiment screenshots, and finally the file name. An outcome is only stated when one of these records it; otherwise
it is "not recorded". Thesis figures are matched by SHA-256 (the same bytes), not by name.

    python tools/screenshots_index.py
"""
import collections, glob, hashlib, json, os, re

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SHOTS = os.path.join(ROOT, "screenshots")
META = os.path.join(ROOT, "metadata")
IMAGE_EXT = (".png", ".gif", ".jpg", ".jpeg")
PURPOSE = {
    "01_Webots_Environment": "The simulated house, the NAO, the charging station, its lights and monitor (Webots exports).",
    "02_System_Architecture": "Architecture diagrams and system views (no images yet: the thesis diagrams are drawn in LaTeX).",
    "03_Robot_Execution": "The robot moving: walking, turning, camera views and camera modes, NAO camera frames with detections "
                          "(camera_<run>/), motion routines.",
    "04_Task_Execution": "Whole tasks: box transfers, cleaning, colour detection; per-experiment key-stage screenshots "
                         "(<experiment id>/).",
    "05_Safety_and_Recovery": "Obstacles, no-go zones, collisions, failures and recovery.",
    "06_Benchmark_Results": "Plots drawn from logged live measurements (paths, coverage, sweeps, timelines).",
    "07_Isaac_Sim": "Reserved for Isaac Sim learning material; ORBIT ROS results do not use Isaac Sim (empty).",
}
WRITERS = [
    ("orbit_ros/nao/screenshot.py (capture_session, tools/capture_evidence.py)", "screenshots/<category>/ + metadata/<category>/"),
    ("orbit_ros/nao/experiment_shots.py (ORBIT_EXPERIMENT_SHOTS)", "screenshots/04_Task_Execution/<experiment id>/"),
    ("orbit_ros/auto_evidence.py (detect_objects frames)", "screenshots/03_Robot_Execution/camera_<run>/"),
    ("tools/build_evidence.py (curated evidence images)", "screenshots/<category>/<run UTC time>_<name>"),
]


def sha(p):
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for b in iter(lambda: f.read(1 << 20), b""): h.update(b)
    return h.hexdigest()


def rel(p):
    return os.path.relpath(p, ROOT).replace("\\", "/")


def stamp_of(name):
    m = re.match(r"(\d{8}T\d{6})", name)
    if not m: return ""
    s = m.group(1)
    return f"{s[:4]}-{s[4:6]}-{s[6:8]} {s[9:11]}:{s[11:13]}"


def evidence_rows():
    p = os.path.join(ROOT, "evidence", "EVIDENCE_INDEX.md")
    if not os.path.exists(p): return {}
    rows = re.findall(r"^\| `([^`]+)` \| (.*?) \| ([^|]+?) \| `([^`]+)` \| `([0-9a-f]+)` \|$",
                      open(p, encoding="utf-8").read(), re.M)
    return {path: {"shows": what, "level": level.strip(), "source": src} for path, what, level, src, _ in rows}


def thesis_figures():
    out = collections.defaultdict(list)
    for d in ("docs/report/figures", "Final_Report/thesis_source/figures"):
        for p in glob.glob(os.path.join(ROOT, d, "*")):
            if p.lower().endswith(IMAGE_EXT): out[sha(p)].append(rel(p))
    return out


def outcome(text):
    t = (text or "").lower()
    for word, label in (("failure", "failure"), ("failed", "failure"), ("rejected", "refused (safety)"),
                        ("before_fix", "before a fix"), ("before fix", "before a fix"), ("after_fix", "after a fix"),
                        ("after fix", "after a fix"), ("diagnos", "debugging"), ("debug", "debugging"),
                        ("recover", "recovery"), ("success", "success"), ("_ok_", "success"), ("status ok", "success")):
        if word in t: return label
    return None


def describe(path, ev, figs):
    name = os.path.basename(path)
    cat = rel(path).split("/")[1]
    side = os.path.join(META, cat, os.path.splitext(name)[0] + ".json")
    row = {"file": name, "when": stamp_of(name), "shows": None, "outcome": None, "source": None, "thesis": None}
    if os.path.exists(side):
        m = json.load(open(side, encoding="utf-8"))
        bits = [m.get("scenario"), f"tool {m['mcp_tool']}" if m.get("mcp_tool") else None,
                f"instruction: {m['instruction']}" if m.get("instruction") else None]
        row["shows"] = "; ".join(b for b in bits if b) or None
        st = m.get("execution_status") or (m.get("result") or {}).get("status") if isinstance(m.get("result"), dict) else m.get("execution_status")
        row["outcome"] = (str(st).lower() if st else None)
        row["source"] = f"sidecar `{rel(side)}` ({m.get('source', '')})"
        if m.get("copied_from_thesis_figure"):          # thesis figure copied into the central folder (9 Dec 2026)
            row["source"] = (f"`{m['original_source']}`" if m.get("original_source") else "source not recorded") + \
                            f"; date from {m.get('timestamp_from', '?')}"
            if not m.get("used_in_thesis"): row["shows"] = "earlier thesis figure, not used in the current thesis"
    e = ev.get(rel(path))
    if e:
        row["shows"] = e["shows"]; row["source"] = f"`{e['source']}` ({e['level']})"
        row["outcome"] = row["outcome"] or outcome(e["shows"])
    if not row["shows"]:
        stem = re.sub(r"^\d{8}T\d{6,}Z?_", "", os.path.splitext(name)[0])
        row["shows"] = stem.replace("_", " ").replace("-", " ") + " (from the file name)"
    row["outcome"] = row["outcome"] or outcome(name) or "not recorded"
    f = figs.get(sha(path))
    if f: row["thesis"] = ", ".join(f"`{x}`" for x in f)
    return row


def main():
    ev, figs = evidence_rows(), thesis_figures()
    lines = ["# ORBIT ROS screenshots (central image folder)", "",
             "This folder is the one authoritative place for the project's images: Webots Supervisor exports, NAO camera",
             "frames and plots drawn from logged live measurements. Thesis, README, reports and the website reuse images",
             "from here; new screenshots are written here directly. Generated by `python tools/screenshots_index.py`",
             "from the recorded information only (capture sidecars in `metadata/<category>/`, `evidence/EVIDENCE_INDEX.md`,",
             "file names); an outcome is given only where one of these records it.", "",
             "Raw per-run images that belong to an experiment record stay with that record under `results_experiments/`",
             "and `results_live/` (with their logs); generated charts of automatic run reports stay in `graphs/`.", "",
             "The Git repository holds only the images that the README, the docs or `evidence/EVIDENCE_INDEX.md` link to;",
             "the full capture set listed here (about 1.4 GB) is kept on the author's machine.", "",
             "## Where new images are written", "", "| Writer | Destination |", "|---|---|"]
    lines += [f"| {w} | `{d}` |" for w, d in WRITERS]
    lines += ["", "## Folders", "", "| Folder | Purpose | Images | Dates (UTC) |", "|---|---|---|---|"]
    per = {}
    for cat in sorted(PURPOSE):
        d = os.path.join(SHOTS, cat)
        imgs = sorted(p for p in glob.glob(os.path.join(d, "**", "*"), recursive=True) if p.lower().endswith(IMAGE_EXT))
        per[cat] = imgs
        dates = sorted(stamp_of(os.path.basename(p))[:10] for p in imgs if stamp_of(os.path.basename(p)))
        span = f"{dates[0]} to {dates[-1]}" if dates else "-"
        lines.append(f"| `{cat}/` | {PURPOSE[cat]} | {len(imgs)} | {span} |")
    for cat, imgs in per.items():
        if not imgs: continue
        lines += ["", f"## {cat}", "", PURPOSE[cat], ""]
        top = [p for p in imgs if os.path.dirname(p) == os.path.join(SHOTS, cat)]
        sub = collections.defaultdict(list)
        for p in imgs:
            if p not in top: sub[rel(os.path.dirname(p)).split("/", 2)[2]].append(p)
        if top:
            lines += ["| File (chronological) | UTC | Shows | Outcome | Source | Thesis figure |", "|---|---|---|---|---|---|"]
            for p in top:
                r = describe(p, ev, figs)
                lines.append(f"| `{r['file']}` | {r['when']} | {r['shows']} | {r['outcome']} | {r['source'] or '-'} | {r['thesis'] or '-'} |")
        if sub:
            lines += ["", "Sub-folders (one per experiment or run; each image has a JSON sidecar beside it):", "",
                      "| Sub-folder | Images | First | Last |", "|---|---|---|---|"]
            for k in sorted(sub):
                ps = sorted(sub[k]); lines.append(f"| `{k}/` | {len(ps)} | `{os.path.basename(ps[0])}` | `{os.path.basename(ps[-1])}` |")
    dup = sorted(glob.glob(os.path.join(META, "*", "*.json")))
    same = [p for p in dup if '"identical_image"' in open(p, encoding="utf-8").read()]
    if same:
        lines += ["", "## Captures whose frame is byte-identical to another image", "",
                  f"{len(same)} capture records (sidecars in `metadata/`) exported exactly the same pixels as an image already in",
                  "this folder (same SHA-256), so the frame is stored once; each sidecar names that image in `identical_image`.", ""]
    logs = sorted(glob.glob(os.path.join(SHOTS, "_move_log_*.json")))
    if logs:
        lines += ["", "## Consolidation records", ""] + [f"- `{rel(p)}`" for p in logs]
    open(os.path.join(SHOTS, "README.md"), "w", encoding="utf-8").write("\n".join(lines) + "\n")
    print(f"{sum(len(v) for v in per.values())} images indexed in screenshots/README.md")


if __name__ == "__main__":
    main()
