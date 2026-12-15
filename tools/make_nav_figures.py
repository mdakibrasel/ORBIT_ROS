"""Thesis navigation figures, redrawn from the original live logs with tools/evidence/nav_maps.py.

    python tools/make_nav_figures.py

  nav_kitchen_map_v2.png      go_to_room kitchen, 4 Dec 2026: results_mcp/nao_session_20261204T222125Z_3752.jsonl, call 29
  nav_tour_house_map.png      tour_house (all four rooms), 4 Dec 2026: same session log, call 49
  dec8_nav_television_v2.png  go_to_object television, 8 Dec 2026: graphs/runs/pid_yolo_live_10492/events.jsonl, call 8

The plotted data (planned A* route, Supervisor pose after every motion, metrics) come only from the logs; the redraw
changes only the presentation (font sizes, legend position, table labels). The previous figure files are kept.
Writes docs/report/figures/nav_figures.sources.json with the source and figure hashes.
"""
import hashlib, json, os, shutil, sys, tempfile
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from tools.evidence import nav_maps  # noqa: E402

FIG = os.path.join(ROOT, "docs", "report", "figures")


def sha(p):
    with open(p, "rb") as f: return hashlib.sha256(f.read()).hexdigest()


def main():
    meta = {}
    with tempfile.TemporaryDirectory() as tmp:
        jobs = [("nav_kitchen_map_v2.png", os.path.join(ROOT, "results_mcp", "nao_session_20261204T222125Z_3752.jsonl"), 29, None),
                ("nav_tour_house_map.png", os.path.join(ROOT, "results_mcp", "nao_session_20261204T222125Z_3752.jsonl"), 49, None),
                ("dec8_nav_television_v2.png", os.path.join(ROOT, "graphs", "runs", "pid_yolo_live_10492", "events.jsonl"), 8, None)]   # already in session-log format (auto_evidence)
        for name, src, call, kind in jobs:
            log = src
            out = os.path.join(tmp, name.split(".")[0])
            rows, written = nav_maps.process(log, out, min_motions=3)
            pick = [p for p in written if os.path.basename(p).startswith(f"{call:03d}_")]
            if len(pick) != 1: raise SystemExit(f"{name}: call {call} not found in {written}")
            dst = os.path.join(FIG, name)
            shutil.copyfile(pick[0], dst)
            meta[name] = {"generated_by": "tools/make_nav_figures.py -> tools/evidence/nav_maps.py",
                          "data": os.path.relpath(src, ROOT).replace("\\", "/") + f" (call {call})",
                          "data_sha256": sha(src), "figure_sha256": sha(dst)}
            print(name, "<-", meta[name]["data"])
    with open(os.path.join(FIG, "nav_figures.sources.json"), "w", encoding="utf-8") as f: json.dump(meta, f, indent=1)


if __name__ == "__main__":
    main()
