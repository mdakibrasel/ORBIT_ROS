"""Clean backup of the report: LaTeX source, bibliography, figures, compiled PDF, curated evidence, and the result files
the report cites. Build artefacts (.aux, .log, .toc, ...), caches and virtual environments are left out. The originals
are only read, never moved or changed.

    python tools/make_report_backup.py [DEST_PARENT]
Creates DEST_PARENT/ORBIT_ROS_report_backup_<UTC stamp>/ (default parent: the folder above the repository) and a .zip
of it, and writes MANIFEST.txt (path, size, sha256) inside.
"""
import glob, hashlib, os, shutil, sys, time, zipfile
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REPORT = os.path.join(ROOT, "docs", "report")
BUILD_JUNK = {".aux", ".log", ".toc", ".lof", ".lot", ".out", ".bbl", ".blg", ".thm", ".synctex", ".gz", ".fls", ".fdb_latexmk", ".xdv"}

# result files and folders the report cites (Appendix A.1), copied whole
RESULTS = [
    "results_experiments/matrix_before_grasp_fix_20261205T060708Z/matrix_results.log",
    "results_experiments/transfer_matrix_logs_20261204",
    "results_experiments/cost_20261205",
    "results_experiments/cost_20261205_completion",
    "results_experiments/cost_20261205_completion_retry1",
    "results_experiments/coverage_after_live_webots_20261205T064012Z",
    "results_experiments/coverage_after_live_webots_20261205T082016Z",
    "results_experiments/coverage_after_live_webots_20261205T095640Z",
    "results_experiments/coverage_before_fake_20261205T043904Z",
    "results_experiments/coverage_after5_fake_20261205T045633Z",
    "results_experiments/unit_tests_20261205",
    "results_experiments/getup_back_search_20261205",
    "results_experiments/station_cycle_20261205T054352Z",
    "results_experiments/camera_after_20261205T060642Z",
    "results_experiments/camera_after_20261205T063352Z",
    "results_live/allcmds_20261204T222125Z/results.json",
    "results_live/allcmds_20261205T121800Z",
    "results_live/allcmds_20261205T162126Z",
    "results_experiments/matrix_settle_retry_20261205",
    "results_experiments/evidence_capture_20261205T163913Z",
    "results_experiments/evidence_capture_20261205T164411Z",
    "results_mcp/nao_session_20261205T121800Z_12464.jsonl",
    "results_mcp/nao_session_20261205T162126Z_1940.jsonl",
    "docs/FIX_LOG_20261204.md",
    # further paths the report names (checked against the LaTeX source on 7 Dec 2026); a * entry copies every match
    "results/graphs/manipulation",
    "results/graphs/motion",
    "results/graphs/navigation/20261204T222125Z_3752",
    "results_experiments/brush_before_room_*",
    "results_experiments/coverage_*",
    "results_experiments/dashboard_20261206T081028Z",
    "results_experiments/dashboard_20261207T191957Z",
    "results_experiments/dashboard_selftest_512_20261207",
    "tools/make_dashboard_figure.py",
    "results_experiments/dock_led_anim_20261206T072335Z",
    "results_experiments/dock_rgb_20261205T055337Z",
    "results_experiments/lighting_previous_*",
    "results_experiments/routine_balance_20261205T014237Z",
    "results_live/allcmds_20261204T222125Z",
    "results_live/benchmark_kitchen_20261124T180157Z",
    "results_mcp/nao_session_20261204T222125Z_3752.jsonl",
    # scripts the report names
    "tools/cost_experiment.py",
    "tools/live/all_commands_live.py",
    "tools/live/dashboard_live.py",
    "tools/live/evidence_capture_live.py",
    "tools/live/shadow_probe_live.py",
]

README = """# ORBIT ROS project report: source backup

Report: "Application of Large Language Models to Control Robots in a Simulation Environment" (BME VIK, Independent
Laboratory 1, VIMIML12). Backup created {stamp} UTC from the project repository.

Status: {status}

## Folders

- `report/`: complete LaTeX source in the BME VIK template.
  - `thesis.tex` is the main file. It sets the title, author, advisor and department.
  - `content/` holds the chapters.
  - `include/` holds the template parts: packages, title page and the student declaration. The generative-AI use
    declaration is not part of this submission (author's decision, 6 Dec 2026) and is not in this backup.
  - `bib/mybib.bib` is the bibliography, typeset with plainnat and natbib.
  - `figures/` holds every figure the report includes.
  - `thesis.pdf` is the compiled report built from exactly this source.
- `evidence/`: curated copies of genuine experiment records (logs, JSON results); their images (Webots screenshots, NAO
  camera frames, plots of logged data) are in the central `screenshots/` folder. `evidence/EVIDENCE_INDEX.md` gives, for
  every file, where it is, what it shows, its evidence level and its original path.
- `results/`: the raw result files and logs the report cites (Appendix A.1), and the scripts it names, under their
  original repository paths.
- `MANIFEST.txt`: every file with its size and sha256.

## Compiling

The source needs pdfLaTeX (tested with MiKTeX 25.12), BibTeX, and the packages loaded in `report/include/packages.tex`.

    cd report
    pdflatex thesis
    bibtex thesis
    pdflatex thesis
    pdflatex thesis

The result is `thesis.pdf`. On Windows, `manual_build.bat` runs the same sequence.

## Not included

LaTeX build artefacts (.aux, .log, .toc, ...), Python caches and virtual environments, and the full simulation code.
The code is in the project repository.
"""


def sha(p):
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for b in iter(lambda: f.read(1 << 20), b""): h.update(b)
    return h.hexdigest()


def copy_tree(src, dst, skip_ext=()):
    for dp, dn, fn in os.walk(src):
        dn[:] = [d for d in dn if d not in ("__pycache__", ".venv", "venv", "pdfenv")]
        for f in fn:
            if os.path.splitext(f)[1].lower() in skip_ext: continue
            s = os.path.join(dp, f); d = os.path.join(dst, os.path.relpath(s, src))
            os.makedirs(os.path.dirname(d), exist_ok=True); shutil.copy2(s, d)


def main():
    parent = sys.argv[1] if len(sys.argv) > 1 else os.path.dirname(ROOT)
    stamp = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime())
    out = os.path.join(parent, f"ORBIT_ROS_report_backup_{stamp}")
    copy_tree(REPORT, os.path.join(out, "report"), skip_ext=BUILD_JUNK)
    copy_tree(os.path.join(ROOT, "evidence"), os.path.join(out, "evidence"))
    pdf_src, pdf_dst = os.path.join(REPORT, "thesis.pdf"), os.path.join(out, "report", "thesis.pdf")
    if not os.path.isfile(pdf_dst) or sha(pdf_dst) != sha(pdf_src):
        raise SystemExit("the backed-up thesis.pdf is not byte-identical to docs/report/thesis.pdf")
    missing = []
    for rel in RESULTS:
        hits = sorted(glob.glob(os.path.join(ROOT, rel))) if "*" in rel else [os.path.join(ROOT, rel)]
        hits = [h for h in hits if os.path.exists(h)]
        if not hits: missing.append(rel); continue
        for s in hits:
            d = os.path.join(out, "results", os.path.relpath(s, ROOT))
            if os.path.isdir(s): copy_tree(s, d)
            else: os.makedirs(os.path.dirname(d), exist_ok=True); shutil.copy2(s, d)
    if missing:
        raise SystemExit("cited result files not found, backup incomplete: " + ", ".join(missing))
    with open(os.path.join(out, "README.md"), "w", encoding="utf-8") as f: f.write(README.format(stamp=stamp, status=os.environ.get("BACKUP_STATUS", "not stated")))
    lines = []
    for dp, dn, fn in os.walk(out):
        for f in sorted(fn):
            p = os.path.join(dp, f); lines.append(f"{os.path.relpath(p, out)}\t{os.path.getsize(p)}\t{sha(p)}")
    with open(os.path.join(out, "MANIFEST.txt"), "w", encoding="utf-8") as f: f.write("\n".join(sorted(lines)) + "\n")
    zpath = out + ".zip"
    with zipfile.ZipFile(zpath, "w", zipfile.ZIP_DEFLATED) as z:
        for dp, dn, fn in os.walk(out):
            for f in fn:
                p = os.path.join(dp, f); z.write(p, os.path.join(os.path.basename(out), os.path.relpath(p, out)))
    print(out); print(zpath); print(f"{len(lines)} files")
    for m in missing: print("missing:", m)


if __name__ == "__main__":
    main()
