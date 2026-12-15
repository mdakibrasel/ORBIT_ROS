"""Build the final thesis submission into Final_Report/ from the editable source in docs/report/.

    python tools/build_final_report.py

1. copies the source (thesis.tex, content/, include/, bib/, figures/, lua/, huplain.bst, magyar.ldf, build files) to
   Final_Report/thesis_source/ (the editable source kept next to the PDF);
2. builds it there: pdflatex, bibtex, pdflatex, pdflatex (MiKTeX), every log kept in Final_Report/build_logs/<stamp>/;
3. checks: LaTeX errors, undefined references and citations, page count and PDF metadata (pdfinfo), the full text
   (pdftotext) for AI-declaration wording, which must not appear (the AI-use declaration and appendix are excluded),
   and the chapter sources with tools/humanize_check.py, where no error-level style rule may remain;
4. writes Final_Report/ORBIT_ROS_Final_Thesis_Submission.pdf (an earlier file of that name is first moved to
   Final_Report/previous_builds/), copies it to docs/report/thesis.pdf, and records size, SHA-256, modification time,
   pages and every check in Final_Report/BUILD_RECORD.json and build_logs/<stamp>/record.json.
Exit code 0 only when every check passed.
"""
import hashlib, json, os, re, shutil, subprocess, sys, time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SRC = os.path.join(ROOT, "docs", "report")
FINAL = os.path.join(ROOT, "Final_Report")
TARGET = os.path.join(FINAL, "ORBIT_ROS_Final_Thesis_Submission.pdf")
COPY = ("thesis.tex", "huplain.bst", "magyar.ldf", "Makefile", "manual_build.bat")
DIRS = ("content", "include", "bib", "figures", "lua")
BUILD_EXT = (".aux", ".bbl", ".blg", ".lof", ".lot", ".out", ".toc", ".thm", ".log", ".pdf")
# wording of an AI-use declaration or appendix; the thesis may name AI as a research topic and Claude as an MCP client
AI_DECLARATION = [r"AI[- ]use declaration", r"declaration (on|of) (the )?use of (generative )?(AI|artificial intelligence)",
                  r"use of (generative )?AI tools", r"generative AI tool", r"AI[- ]assisted (writing|text)",
                  r"ChatGPT", r"was (written|drafted|produced) (with|using) (the help of )?(an? )?(AI|large language model)",
                  r"AI appendix", r"AI-generated (text|content)"]


def sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b""): h.update(chunk)
    return h.hexdigest()


def run(cmd, cwd, log):
    p = subprocess.run(cmd, cwd=cwd, capture_output=True, text=True, encoding="utf-8", errors="replace", timeout=900)
    with open(log, "w", encoding="utf-8") as fh: fh.write(f"$ {' '.join(cmd)}\nexit {p.returncode}\n\n{p.stdout}\n{p.stderr}")
    return p.returncode


def humanize_errors(src):
    """Run tools/humanize_check.py over the chapter sources; only error-level findings block a build."""
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    from humanize_check import EXTENSIONS, check_text
    out = []
    content = os.path.join(src, "content")
    for name in sorted(os.listdir(content)):
        path = os.path.join(content, name)
        if not os.path.isfile(path):
            continue
        kind = EXTENSIONS.get(os.path.splitext(name)[1].lower())
        if not kind:
            continue
        text = open(path, encoding="utf-8", errors="replace").read()
        for f in check_text(path, text, kind, 35, 4):
            if f.severity == "error":
                out.append({"file": os.path.relpath(path, ROOT), "line": f.line,
                            "rule": f.rule, "message": f.message, "excerpt": f.excerpt})
    return out


def main():
    stamp = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime())
    build = os.path.join(FINAL, "thesis_source")
    logs = os.path.join(FINAL, "build_logs", stamp)
    os.makedirs(logs, exist_ok=True)
    if os.path.isdir(build): shutil.rmtree(build)              # a copy of docs/report, rebuilt from it every time
    os.makedirs(build)
    for f in COPY:
        if os.path.exists(os.path.join(SRC, f)): shutil.copy2(os.path.join(SRC, f), build)
    for d in DIRS:
        shutil.copytree(os.path.join(SRC, d), os.path.join(build, d),
                        ignore=shutil.ignore_patterns(*[f"*{e}" for e in BUILD_EXT if e != ".pdf"]))
    codes = []
    steps = [("1_pdflatex", ["pdflatex", "-interaction=nonstopmode", "-halt-on-error", "thesis"]),
             ("2_bibtex", ["bibtex", "thesis"]),
             ("3_pdflatex", ["pdflatex", "-interaction=nonstopmode", "-halt-on-error", "thesis"]),
             ("4_pdflatex", ["pdflatex", "-interaction=nonstopmode", "-halt-on-error", "thesis"])]
    for name, cmd in steps:
        codes.append((name, run(cmd, build, os.path.join(logs, name + ".txt"))))
    for f in ("thesis.log", "thesis.blg"):
        if os.path.exists(os.path.join(build, f)): shutil.copy2(os.path.join(build, f), logs)
    pdf = os.path.join(build, "thesis.pdf")
    rec = {"built_utc": stamp, "source": "docs/report", "build_dir": "Final_Report/thesis_source",
           "steps": dict(codes), "checks": {}}
    log_text = open(os.path.join(build, "thesis.log"), encoding="latin-1").read() if os.path.exists(os.path.join(build, "thesis.log")) else ""
    rec["checks"]["latex_errors"] = len(re.findall(r"^! ", log_text, re.M))
    rec["checks"]["undefined_references"] = sorted(set(re.findall(r"Reference `([^']+)' on page \d+ undefined", log_text)))
    rec["checks"]["undefined_citations"] = sorted(set(re.findall(r"Citation `([^']+)' on page \d+ undefined", log_text)))
    rec["checks"]["rerun_warning"] = "Rerun to get cross-references right" in log_text
    rec["checks"]["overfull_hboxes"] = len(re.findall(r"^Overfull \\hbox", log_text, re.M))
    rec["checks"]["humanize_errors"] = humanize_errors(SRC)
    ok = os.path.exists(pdf) and all(c == 0 for _n, c in codes)
    if os.path.exists(pdf):
        info = subprocess.run(["pdfinfo", pdf], capture_output=True, text=True, errors="replace").stdout
        rec["pdfinfo"] = dict(l.split(":", 1) for l in info.splitlines() if ":" in l)
        rec["pdfinfo"] = {k.strip(): v.strip() for k, v in rec["pdfinfo"].items()}
        txt = os.path.join(logs, "thesis.txt")
        subprocess.run(["pdftotext", "-layout", pdf, txt], capture_output=True)
        text = open(txt, encoding="utf-8", errors="replace").read() if os.path.exists(txt) else ""
        rec["checks"]["text_chars"] = len(text)
        hits = []
        for pat in AI_DECLARATION:
            for m in re.finditer(pat, text, re.I):
                hits.append({"pattern": pat, "context": text[max(0, m.start() - 80):m.end() + 80].replace("\n", " ")})
        rec["checks"]["ai_declaration_hits"] = hits
        rec["checks"]["claude_mentions"] = [text[max(0, m.start() - 60):m.end() + 60].replace("\n", " ")
                                            for m in re.finditer(r"Claude", text)]
        ok = ok and rec["checks"]["text_chars"] > 10000 and not hits
    ok = ok and not rec["checks"]["latex_errors"] and not rec["checks"]["undefined_references"] \
        and not rec["checks"]["undefined_citations"] and not rec["checks"]["humanize_errors"]
    rec["passed"] = bool(ok)
    if os.path.exists(pdf):
        if os.path.exists(TARGET):
            prev = os.path.join(FINAL, "previous_builds")
            os.makedirs(prev, exist_ok=True)
            when = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime(os.path.getmtime(TARGET)))
            shutil.move(TARGET, os.path.join(prev, f"ORBIT_ROS_Final_Thesis_Submission_{when}.pdf"))
        shutil.copy2(pdf, TARGET)
        if ok: shutil.copy2(pdf, os.path.join(SRC, "thesis.pdf"))
        st = os.stat(TARGET)
        rec["pdf"] = {"path": TARGET, "bytes": st.st_size, "sha256": sha256(TARGET),
                      "modified_local": time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(st.st_mtime)),
                      "modified_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime(st.st_mtime)),
                      "pages": int(rec.get("pdfinfo", {}).get("Pages", "0") or 0)}
    for path in (os.path.join(logs, "record.json"), os.path.join(FINAL, "BUILD_RECORD.json")):
        with open(path, "w", encoding="utf-8") as fh: json.dump(rec, fh, indent=1)
    print(json.dumps({"passed": rec["passed"], "steps": rec["steps"], "pdf": rec.get("pdf"),
                      **{k: v for k, v in rec["checks"].items() if k not in ("claude_mentions",)}}, indent=1))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
