"""Thesis figure: the latest verified transfer results, one panel per experiment (experiments are never pooled).

    python tools/make_latest_transfer_figure.py [ROUTE_RUN_DIR ...]

Left panel  - transfer matrix 4, 5 Dec 2026: status and Supervisor-measured placement error of each of the 8 calls,
              read from results_experiments/matrix_before_grasp_fix_20261205T060708Z/matrix_results.log.
Right panel - six-box route runs, 8 Dec 2026: routes driven ok and routes verified (of 16) per run, read from each run's
              summary.json (default: the three runs of Table "routes"; pass run folders to choose others).
Writes docs/report/figures/latest_transfer_results.png and .sources.json (source and figure sha256).
"""
import hashlib, json, os, sys
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
M4 = os.path.join(ROOT, "results_experiments", "matrix_before_grasp_fix_20261205T060708Z", "matrix_results.log")
RUNS = [os.path.join(ROOT, "results_experiments", f"box_routes_20261208T{t}") for t in ("071818Z", "131553Z", "161410Z")]
OUT = os.path.join(ROOT, "docs", "report", "figures", "latest_transfer_results.png")


def sha(p):
    with open(p, "rb") as f: return hashlib.sha256(f.read()).hexdigest()


def matrix4():
    rows = []
    for line in open(M4, encoding="utf-8"):
        line = line.strip()
        if not line.startswith('{"pair"'): continue
        d = json.loads(line)
        pair = d["pair"]
        task = f"{pair[0]}→{pair[1]}" if pair[0] != "?" else "return"
        rows.append({"label": f"{d['colour']} {task}", "status": d["status"], "err_mm": 1000 * d["placement_error_m"],
                     "colour": d["colour"]})
    return rows


def main():
    runs = [os.path.abspath(p) for p in sys.argv[1:]] or RUNS
    import matplotlib; matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    m4 = matrix4()
    sums = [json.load(open(os.path.join(r, "summary.json"), encoding="utf-8")) for r in runs]
    fig, (a, b) = plt.subplots(1, 2, figsize=(11, 4.4), dpi=200, gridspec_kw={"width_ratios": [1.35, 1]})
    cols = {"red": "#d93025", "blue": "#1a73e8", "orange": "#f29900", "green": "#188038", "purple": "#8e24aa", "yellow": "#f9ab00"}
    xs = range(len(m4))
    a.bar(xs, [r["err_mm"] for r in m4], color=[cols.get(r["colour"], "grey") for r in m4], edgecolor="#3c4043", lw=0.6)
    for x, r in zip(xs, m4):
        a.text(x, r["err_mm"] + 0.15, f"{r['err_mm']:.1f}\n{r['status']}", ha="center", va="bottom", fontsize=8.5)
    a.set_xticks(list(xs)); a.set_xticklabels([r["label"] for r in m4], rotation=35, ha="right", fontsize=9)
    a.set_ylabel("placement error (mm, Supervisor)", fontsize=10); a.set_ylim(0, max(r["err_mm"] for r in m4) * 1.45 + 0.5)
    ok = sum(r["status"] == "ok" for r in m4)
    a.set_title(f"Transfer matrix 4, 5 Dec 2026: {ok} of {len(m4)} calls ok", fontsize=10.5, loc="left")
    a.spines[["top", "right"]].set_visible(False)
    labels = [s["started_utc"][9:11] + ":" + s["started_utc"][11:13] for s in sums]
    w = 0.36
    bx = range(len(sums))
    b1 = b.bar([x - w / 2 for x in bx], [s["routes_driven_ok"] for s in sums], w, color="#8ab4f8", edgecolor="#1a73e8", label="driven ok")
    b2 = b.bar([x + w / 2 for x in bx], [s["routes_verified"] for s in sums], w, color="#81c995", edgecolor="#188038", label="verified")
    for bars in (b1, b2):
        for r in bars: b.text(r.get_x() + r.get_width() / 2, r.get_height() + 0.2, str(int(r.get_height())), ha="center", fontsize=9)
    b.axhline(16, color="#5f6368", lw=0.8, ls="--"); b.text(len(sums) - 0.45, 16.25, "16 routes per run", ha="right", fontsize=8.5, color="#5f6368")
    b.set_xticks(list(bx)); b.set_xticklabels([f"run {l} UTC" for l in labels], fontsize=9)
    b.set_ylim(0, 18.5); b.set_ylabel("routes", fontsize=10)
    b.set_title("Six-box route runs, 8 Dec 2026", fontsize=10.5, loc="left")
    b.legend(fontsize=9, frameon=False, loc="upper right", bbox_to_anchor=(1.0, 0.84))
    b.spines[["top", "right"]].set_visible(False)
    fig.tight_layout()
    fig.savefig(OUT); plt.close(fig)
    meta = {"matrix4": {"source": os.path.relpath(M4, ROOT).replace("\\", "/"), "sha256": sha(M4)},
            "route_runs": {os.path.relpath(r, ROOT).replace("\\", "/"): sha(os.path.join(r, "summary.json")) for r in runs},
            "figure_sha256": sha(OUT)}
    json.dump(meta, open(os.path.splitext(OUT)[0] + ".sources.json", "w", encoding="utf-8"), indent=1)
    print(OUT)


if __name__ == "__main__":
    main()
