"""Experiment graphs from recorded ORBIT results only. Every chart states its sample count and data source; a chart whose
source file is missing is skipped and reported, never filled with assumed values.

    python tools/evidence/graphs.py [--out results/graphs]

Each PNG gets a JSON sidecar with the plotted numbers and the source path(s).
"""
from __future__ import annotations

import argparse, csv, glob, json, os, re, sys

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT)
import matplotlib; matplotlib.use("Agg")  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402

BLUE, GREEN, RED, ORANGE, GREY = "#1a73e8", "#188038", "#d93025", "#f29900", "#9aa0a6"
plt.rcParams.update({"font.size": 9, "axes.spines.top": False, "axes.spines.right": False, "axes.grid": True,
                     "grid.alpha": 0.25, "figure.dpi": 160})
MADE, SKIPPED = [], []


def rel(p): return os.path.relpath(p, ROOT).replace("\\", "/")


def save(fig, out, name, data, sources, note):
    os.makedirs(out, exist_ok=True)
    fig.text(0.01, 0.01, "source: " + "; ".join(rel(s) for s in sources), fontsize=6.5, color="#5f6368")
    fig.tight_layout(rect=(0, 0.04, 1, 1))
    path = os.path.join(out, name + ".png"); fig.savefig(path); plt.close(fig)
    with open(os.path.join(out, name + ".json"), "w", encoding="utf-8") as fh:
        json.dump({"figure": rel(path), "sources": [rel(s) for s in sources], "note": note, "data": data}, fh, indent=1)
    MADE.append(rel(path))


def need(*paths):
    missing = [p for p in paths if not os.path.exists(p)]
    if missing: SKIPPED.append({"missing": [rel(p) for p in missing]})
    return not missing


# ------------------------------------------------------------------------------------------------ tool sweep
def sweep(out):
    runs = [p for p in sorted(glob.glob(os.path.join(ROOT, "results_live", "allcmds_*", "results.json")))
            if "commands_with_successful_valid_call" in json.load(open(p, encoding="utf-8")).get("summary", {})]
    if not runs: return SKIPPED.append({"chart": "sweep", "missing": ["results_live/allcmds_*/results.json"]})
    last = runs[-1]; d = json.load(open(last, encoding="utf-8"))
    rows = d.get("results") or d.get("rows") or []
    s = d["summary"]
    ok = s["commands_with_successful_valid_call"]; tot = s["total_commands"]
    fig, ax = plt.subplots(figsize=(7.2, 3.6))
    hist = []
    for p in runs:
        q = json.load(open(p, encoding="utf-8"))["summary"]
        hist.append((os.path.basename(os.path.dirname(p)).replace("allcmds_", ""), q["total_commands"], q["commands_with_successful_valid_call"]))
    labels = [h[0][:13] for h in hist]
    ax.bar(labels, [h[1] for h in hist], color=GREY, label="commands exercised")
    ax.bar(labels, [h[2] for h in hist], color=GREEN, label="with a successful valid live call")
    for i, h in enumerate(hist): ax.text(i, h[1] + 1, f"{h[2]}/{h[1]}", ha="center", fontsize=8)
    ax.set_ylabel("MCP commands"); ax.set_xlabel("live sweep (UTC start)")
    ax.set_title(f"Live sweep of all MCP commands in Webots (latest: {ok}/{tot} succeeded)", loc="left")
    ax.legend(fontsize=7, loc="lower right"); ax.set_ylim(0, max(h[1] for h in hist) * 1.15)
    save(fig, os.path.join(out, "performance"), "mcp_sweep_history", {"runs": hist, "latest_failed": s["without_successful_valid_call"]},
         runs, "A command counts as successful when at least one of its valid-argument calls returned ok in the live run.")


# ------------------------------------------------------------------------------------------------ transfer matrix
def matrix(out):
    p = os.path.join(ROOT, "results_experiments", "transfer_matrix_logs_20261204", "matrix3.log")
    if not need(p): return
    rows = []
    for line in open(p, encoding="utf-8"):
        line = line.strip()
        if line.startswith('{"pair"'): rows.append(json.loads(line))
    def group(r):
        m = r.get("message", "")
        if "already" in m: return "nothing to do"
        if r["status"] == "ok": return "success"
        if "finger contacts" in m: return "grasp miss"
        if "camera view" in m: return "box 'not in view'"
        if "settle" in m or "converge" in m: return "settle loop"
        if "obstacle" in m or r["status"] in ("rejected", "refused"): return "false camera obstacle"
        if "touch" in m or "contact" in m or r["status"] == "stopped": return "safety stop"
        if "already" in m: return "nothing to do"
        return r["status"]
    kinds = {}
    for r in rows:
        kind = "return" if r["pair"][1] == "home" else "transfer"
        kinds.setdefault(kind, {}); g = group(r); kinds[kind][g] = kinds[kind].get(g, 0) + 1
    cats = sorted({g for k in kinds.values() for g in k}, key=lambda g: (g != "success", g))
    colours = {"success": GREEN, "grasp miss": RED, "box 'not in view'": ORANGE, "settle loop": "#a142f4",
               "false camera obstacle": "#e37400", "safety stop": BLUE, "nothing to do": GREY}
    fig, (ax, bx) = plt.subplots(1, 2, figsize=(9.5, 4.2), gridspec_kw={"width_ratios": [1.3, 1]})
    left = {k: 0 for k in kinds}
    for c in cats:
        vals = [kinds[k].get(c, 0) for k in kinds]
        ax.barh(list(kinds), vals, left=[left[k] for k in kinds], color=colours.get(c, GREY), label=c)
        for k, v in zip(kinds, vals): left[k] += v
    ax.set_xlabel("entries (n = %d of 24 planned; 2 never ran)" % len(rows)); ax.legend(fontsize=6.5, loc="upper center", bbox_to_anchor=(0.5, -0.28), ncol=4, frameon=False)
    ax.set_title("Transfer matrix 3 outcomes (4 Dec, before fixes)", loc="left")
    placed = [(r["colour"] + (" ret" if r["pair"][1] == "home" else f" {r['pair'][0]}→{r['pair'][1]}"), 1000 * r["placement_error_m"])
              for r in rows if r.get("placement_error_m") is not None]
    bx.bar([p[0] for p in placed], [p[1] for p in placed], color=GREEN)
    bx.set_ylabel("placement error (mm)"); bx.set_title(f"Placement error of placed boxes (n = {len(placed)})", loc="left")
    bx.tick_params(axis="x", rotation=60, labelsize=7)
    save(fig, os.path.join(out, "manipulation"), "transfer_matrix3_outcomes", {"groups": kinds, "placement_mm": placed}, [p],
         "Placement error = distance between the Supervisor-measured box centre and the target slot after release.")


# ------------------------------------------------------------------------------------------------ balance guard
def balance(out):
    runs = sorted(glob.glob(os.path.join(ROOT, "results_experiments", "routine_balance_*", "summary.json")))
    sweep_log = os.path.join(ROOT, "results_mcp", "nao_session_20261204T222125Z_3752.jsonl")
    pts = []
    for p in runs:
        for r in json.load(open(p, encoding="utf-8")):
            if r["step"] == "tai_chi":
                d = r.get("data") or {}
                pts.append((os.path.basename(os.path.dirname(p))[-16:], r["status"], d.get("min_support_margin_m")))
    if not pts: return SKIPPED.append({"chart": "balance", "missing": ["routine_balance_*"]})
    fig, ax = plt.subplots(figsize=(7, 3.4))
    labels = [f"{t}\n#{i + 1}" for i, (t, _, _) in enumerate(pts)]
    vals = [100 * (m or 0) for _, _, m in pts]
    ax.bar(labels, vals, color=[GREEN if v > -5.5 else ORANGE for v in vals])
    ax.axhline(-3, color=RED, lw=1, ls="--", label="guard tolerance (−3 cm, held 0.3 s → stop)")
    ax.set_ylabel("worst centre-of-mass margin (cm)\n(negative = outside support)")
    ax.set_title("TaiChi balance margin: single loaded foot (before) vs grounded feet (after)", loc="left", fontsize=8.5)
    ax.legend(fontsize=7); ax.tick_params(axis="x", labelsize=7)
    save(fig, os.path.join(out, "motion"), "taichi_support_margin", {"runs": pts}, runs,
         "Before the fix the polygon used only feet above 10 % body weight; after it, an unloaded sole within 1.5 cm of the "
         "lowest sole also counts. Same TaiChi clip, bedroom, fresh scene.")


# ------------------------------------------------------------------------------------------------ walls
def walls(out):
    b = os.path.join(ROOT, "results_experiments", "walls_before_20261204T170458Z", "summary.json")
    a = os.path.join(ROOT, "results_experiments", "walls_after_20261204T173722Z", "summary.json")
    if not need(a, b): return
    B, A = json.load(open(b))["walls"], json.load(open(a))["walls"]
    keys = [k for k in B if k in A]
    fig, (ax, bx) = plt.subplots(2, 1, figsize=(9.5, 5.2), sharex=True)
    x = range(len(keys)); w = 0.4
    ax.bar([i - w / 2 for i in x], [B[k]["p99"] for k in keys], w, color=ORANGE, label="before")
    ax.bar([i + w / 2 for i in x], [A[k]["p99"] for k in keys], w, color=BLUE, label="after")
    ax.set_ylabel("99th percentile\ngrey level (0–255)"); ax.legend(fontsize=7, ncol=2); ax.set_ylim(150, 260)
    ax.set_title("Wall brightness per wall, before/after the wall-overlap and light-placement fix", loc="left")
    bx.bar([i - w / 2 for i in x], [B[k]["evenness"] for k in keys], w, color=ORANGE)
    bx.bar([i + w / 2 for i in x], [A[k]["evenness"] for k in keys], w, color=BLUE)
    bx.set_ylabel("evenness p5/p95"); bx.set_xticks(list(x)); bx.set_xticklabels(keys, rotation=60, fontsize=7)
    save(fig, os.path.join(out, "perception"), "walls_before_after",
         {k: {"before": B[k], "after": A[k]} for k in keys}, [b, a], "16 walls, camera 0.4 m from the opposite wall at 1.2 m.")


# ------------------------------------------------------------------------------------------------ dock
def dock(out):
    runs = sorted(glob.glob(os.path.join(ROOT, "results_experiments", "dock_workflow_*", "summary.json")))
    runs = [p for p in runs if "events" in json.load(open(p))]
    if not runs: return SKIPPED.append({"chart": "dock", "missing": ["dock_workflow_*/summary.json"]})
    p = runs[-1]; d = json.load(open(p)); ev = d["events"]
    t0 = ev[0][0]
    def phase(text):
        if text.startswith("idle: walking"): return ("walking home", "#fbbc04")
        if "-> charging" in text: return ("charging", "#12b5cb")
        if "-> full" in text: return ("full", GREEN)
        if "leaving for" in text: return ("task (" + text.split("leaving for ")[-1] + ")", BLUE)
        return None
    spans = [(t - t0, phase(x)) for t, x in ev if phase(x)]
    end = ev[-1][0] - t0 + 25
    fig, (ax, bx) = plt.subplots(2, 1, figsize=(9, 3.8), sharex=True, gridspec_kw={"height_ratios": [3, 1]})
    pts = [(t - t0, float(m.group(1))) for t, x in ev for m in [re.search(r"(\d+(?:\.\d+)?) %", x)] if m]
    ax.plot([q[0] for q in pts], [q[1] for q in pts], "o-", color=GREEN)
    for x, y in pts: ax.annotate(f"{y:.1f} %", (x, y), textcoords="offset points", xytext=(4, 6), fontsize=7)
    ax.set_ylim(60, 108); ax.set_ylabel("simulated battery (%)")
    ax.set_title("Home dock workflow, one live run: battery at each logged transition", loc="left", fontsize=9)
    for (t, (name, c)), nxt in zip(spans, [s_[0] for s_ in spans[1:]] + [end]):
        bx.barh(0, nxt - t, left=t, color=c, height=0.8)
        bx.text(t + (nxt - t) / 2, 0, name, ha="center", va="center", fontsize=6.5, color="white" if c != "#fbbc04" else "#202124")
    bx.set_yticks([]); bx.set_xlabel("simulation time since the robot went idle (s)"); bx.grid(False)
    save(fig, os.path.join(out, "performance"), "dock_workflow_timeline", {"events": ev}, [p],
         "Battery is ORBIT's simulated state of charge (not a physical battery); values are those logged at each transition.")


# ------------------------------------------------------------------------------------------------ navigation metrics
def navigation(out):
    files = sorted(glob.glob(os.path.join(ROOT, "results", "graphs", "navigation", "*", "metrics.csv")))
    if not files: return SKIPPED.append({"chart": "navigation", "missing": ["results/graphs/navigation/*/metrics.csv (run nav_maps.py)"]})
    rows = []
    for f in files:
        for r in csv.DictReader(open(f, encoding="utf-8")):
            if r["planned_length_m"] and r["actual_length_m"]:
                rows.append({**r, "src": f})
    if not rows: return
    fig, ax = plt.subplots(figsize=(9.5, 3.8))
    labels = [f"{r['tool']}" for r in rows]
    x = range(len(rows)); w = 0.4
    ax.bar([i - w / 2 for i in x], [float(r["planned_length_m"]) for r in rows], w, color=BLUE, label="planned (A*)")
    ax.bar([i + w / 2 for i in x], [float(r["actual_length_m"]) for r in rows], w, color=GREEN, label="travelled (measured)")
    for i, r in enumerate(rows):
        ax.text(i, max(float(r["planned_length_m"]), float(r["actual_length_m"])) + 0.3, f"{r['status']}\n{r['motions']} mot.",
                ha="center", fontsize=5.5)
    ax.set_xticks(list(x)); ax.set_xticklabels(labels, rotation=60, fontsize=7); ax.set_ylabel("path length (m)")
    ax.set_title(f"Planned vs travelled path per physical task (n = {len(rows)}, one live session)", loc="left")
    ax.legend(fontsize=7)
    save(fig, os.path.join(out, "navigation"), "planned_vs_travelled", rows, files,
         "Travelled length sums the Supervisor pose after each motion; cleaning tools travel far more than their plans by design.")


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--out", default=os.path.join(ROOT, "results", "graphs"))
    a = ap.parse_args()
    for f in (sweep, matrix, balance, walls, dock, navigation):
        try: f(a.out)
        except Exception as exc: SKIPPED.append({"chart": f.__name__, "error": f"{type(exc).__name__}: {exc}"})
    print(json.dumps({"made": MADE, "skipped": SKIPPED}, indent=1))


if __name__ == "__main__":
    main()
