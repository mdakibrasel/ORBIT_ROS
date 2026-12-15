"""Compile the thesis source in a temporary folder and report problems. Final_Report/ and docs/report/ stay untouched.

    .venv/Scripts/python.exe tools/check_thesis_build.py OUTDIR [--png 12,13]

Same steps and log checks as tools/build_final_report.py, for use while the text is still changing. OUTDIR must not
exist yet. It keeps the PDF and the logs; --png also renders the listed pages at 110 dpi.
"""
import json, os, re, shutil, subprocess, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from build_final_report import AI_DECLARATION, BUILD_EXT, COPY, DIRS, SRC, humanize_errors, run


def main(argv):
    if not argv or argv[0].startswith("-"):
        print(__doc__); return 2
    out = os.path.abspath(argv[0]); os.makedirs(out)
    for f in COPY:
        if os.path.exists(os.path.join(SRC, f)): shutil.copy2(os.path.join(SRC, f), out)
    for d in DIRS:
        shutil.copytree(os.path.join(SRC, d), os.path.join(out, d),
                        ignore=shutil.ignore_patterns(*[f"*{e}" for e in BUILD_EXT if e != ".pdf"]))
    tex = ["pdflatex", "-interaction=nonstopmode", "-halt-on-error", "thesis"]
    codes = [run(cmd, out, os.path.join(out, f"step{k}.txt")) for k, cmd in enumerate((tex, ["bibtex", "thesis"], tex, tex), 1)]
    with open(os.path.join(out, "thesis.log"), encoding="latin-1") as f: log = f.read()
    subprocess.run(["pdftotext", "-layout", "thesis.pdf", "thesis.txt"], cwd=out, capture_output=True)
    with open(os.path.join(out, "thesis.txt"), encoding="utf-8", errors="replace") as f: text = f.read()
    pages = re.search(r"Output written on thesis\.pdf \((\d+) pages", log)
    rep = {"exit_codes": codes, "pages": int(pages.group(1)) if pages else 0,
           "latex_errors": len(re.findall(r"^! ", log, re.M)),
           "undefined": sorted(set(re.findall(r"(?:Reference|Citation) `([^']+)' on page \d+ undefined", log))),
           "overfull_hboxes": len(re.findall(r"^Overfull \\hbox", log, re.M)),
           "humanize_errors": humanize_errors(SRC),
           "ai_declaration_hits": [p for p in AI_DECLARATION if re.search(p, text, re.I)]}
    if "--png" in argv:
        for p in argv[argv.index("--png") + 1].split(","):
            subprocess.run(["pdftoppm", "-r", "110", "-png", "-f", p, "-l", p, "thesis.pdf", "page"], cwd=out)
    print(json.dumps(rep, indent=1))
    return 0 if rep["pages"] and not any(codes) and not any(v for k, v in rep.items() if k not in ("exit_codes", "pages")) else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
