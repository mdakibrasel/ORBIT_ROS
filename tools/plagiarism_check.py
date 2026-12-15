"""Local text-similarity (plagiarism) check of the thesis against the papers it cites.

What it does
  1. Extracts the prose of the thesis chapters (Final_Report/thesis_source/content/*.tex, in \\include order),
     dropping LaTeX commands, maths, code listings and citation keys, and remembering file:line for every word.
  2. With --fetch, downloads the open-access full text of every entry in bib/mybib.bib (arXiv first, otherwise the
     OpenAlex open-access PDF) into .plagiarism_cache/ (gitignored: the papers' copyright stays with their authors).
     Extra sources can be added as .pdf/.txt/.tex/.md files in a folder given with --extra.
  3. Finds every run of at least --min-words words whose word n-grams (--n) also occur in a source, merges them into
     passages and writes Final_Report/plagiarism/similarity_report.md with file:line, the source and the text.

Limits (stated in the report too): this is not Turnitin. It does not search the web, student-thesis databases or
paywalled papers, and it detects copied or lightly edited wording, not paraphrase of ideas. A match inside quotation
marks with a citation is legitimate; every other match should be rewritten in your own words or quoted and cited.

Run (pypdf is only needed for --fetch / PDF sources):
  uv run --no-project --with pypdf python tools/plagiarism_check.py --fetch
  uv run --no-project --with pypdf python tools/plagiarism_check.py            # reuse the cache
"""
from __future__ import annotations

import argparse
import json
import re
import sys
import time
import urllib.parse
import urllib.request
from collections import defaultdict
from dataclasses import dataclass, field
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
THESIS_DIR = ROOT / "Final_Report" / "thesis_source"
CACHE = ROOT / ".plagiarism_cache"
REPORT = ROOT / "Final_Report" / "plagiarism" / "similarity_report.md"
UA = {"User-Agent": "thesis-similarity-check/1.0 (local academic use)"}

# ---------------------------------------------------------------- thesis text ----------------------------------
SKIP_ENVS = ("equation", "align", "gather", "multline", "lstlisting", "verbatim", "minted", "tikzpicture", "comment",
             "displaymath", "math")
DROP_CMDS = r"cite[a-z]*|[a-zA-Z]*ref|label|includegraphics|url|input|include|bibliography[a-z]*|hspace|vspace|" \
            r"setlength|addcontentsline|newcommand|renewcommand|usepackage|documentclass|begin|end"


def tex_files() -> list[Path]:
    main = (THESIS_DIR / "thesis.tex").read_text(encoding="utf-8")
    files = []
    for line in main.splitlines():
        line = line.split("%", 1)[0]
        for m in re.finditer(r"\\(?:include|input)\{(content/[^}]+)\}", line):
            p = THESIS_DIR / (m.group(1) if m.group(1).endswith(".tex") else m.group(1) + ".tex")
            if p.exists():
                files.append(p)
    return files


def strip_line(s: str) -> str:
    s = re.sub(r"(?<!\\)%.*", "", s)
    s = re.sub(r"\$\$.*?\$\$|\$[^$]*\$|\\\(.*?\\\)|\\\[.*?\\\]", " ", s)
    s = re.sub(r"\\href\{[^}]*\}\{([^}]*)\}", r"\1", s)
    s = re.sub(r"\\(?:%s)\*?(?:\[[^\]]*\])*(?:\{[^}]*\})*" % DROP_CMDS, " ", s)
    s = re.sub(r"\\[a-zA-Z@]+\*?(?:\[[^\]]*\])?", " ", s)
    s = s.replace("~", " ").replace("\\_", "_").replace("\\&", "&").replace("\\%", "%")
    return re.sub(r"[{}\\]", " ", s)


def thesis_tokens() -> tuple[list[str], list[tuple[str, int]], dict[tuple[str, int], str]]:
    words, where, raw = [], [], {}
    for f in tex_files():
        rel = f.relative_to(THESIS_DIR).as_posix()
        skip = None
        for i, line in enumerate(f.read_text(encoding="utf-8").splitlines(), 1):
            if skip:
                if re.search(r"\\end\{%s\*?\}" % skip, line):
                    skip = None
                continue
            m = re.search(r"\\begin\{(%s)\*?\}" % "|".join(SKIP_ENVS), line)
            if m:
                skip = m.group(1)
                if re.search(r"\\end\{%s\*?\}" % skip, line):
                    skip = None
                continue
            raw[(rel, i)] = line
            for w in normalise(strip_line(line)):
                words.append(w)
                where.append((rel, i))
    return words, where, raw


def normalise(text: str) -> list[str]:
    text = text.replace("\u2019", "'").replace("\ufb01", "fi").replace("\ufb02", "fl")
    return re.findall(r"[a-z0-9]+(?:'[a-z]+)?", text.lower())


# ---------------------------------------------------------------- sources --------------------------------------
@dataclass
class Entry:
    key: str
    title: str = ""
    doi: str = ""
    arxiv: str = ""
    fields: dict = field(default_factory=dict)


def parse_bib(path: Path) -> list[Entry]:
    out = []
    for m in re.finditer(r"@\w+\{([^,]+),(.*?)\n\}", path.read_text(encoding="utf-8"), re.S):
        body = m.group(2)
        e = Entry(m.group(1).strip())
        t = re.search(r"\btitle\s*=\s*\{(.*)\},?\s*$", body, re.M)
        e.title = re.sub(r"[{}]", "", t.group(1)) if t else ""
        d = re.search(r"\bdoi\s*=\s*\{([^}]+)\}", body)
        e.doi = d.group(1).strip() if d else ""
        a = re.search(r"(?:arXiv[:\s]*|arxiv\.org/abs/|eprint\s*=\s*\{)(\d{4}\.\d{4,5})", body, re.I)
        e.arxiv = a.group(1) if a else ""
        if not e.arxiv and e.doi.lower().startswith("10.48550/arxiv."):
            e.arxiv = e.doi.split(".", 2)[-1]
        e.fields["web"] = bool(re.search(r"\\url\{|\burl\s*=", body)) and not (e.doi or e.arxiv)
        out.append(e)
    return out


def http_get(url: str, timeout: int = 60) -> bytes:
    req = urllib.request.Request(url, headers=UA)
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return r.read()


def openalex_pdf(e: Entry) -> tuple[str, str]:
    """Return (arxiv_id, pdf_url) from OpenAlex, looked up by DOI or title."""
    sel = "select=title,ids,best_oa_location,locations"
    if e.doi:
        url = f"https://api.openalex.org/works/doi:{urllib.parse.quote(e.doi)}?{sel}"
        works = [json.loads(http_get(url))]
    else:
        url = f"https://api.openalex.org/works?search={urllib.parse.quote(e.title)}&per-page=3&{sel}"
        works = json.loads(http_get(url)).get("results", [])
        # both titles must match (Jaccard), so a short title cannot match a longer, different paper
        want = set(normalise(e.title))
        works = [w for w in works if want and len(want & (got := set(normalise(w.get("title") or "")))) /
                 len(want | got) > 0.8]
    for w in works:
        for loc in w.get("locations") or []:
            u = (loc.get("landing_page_url") or "") + " " + (loc.get("pdf_url") or "")
            m = re.search(r"arxiv\.org/(?:abs|pdf)/(\d{4}\.\d{4,5})", u)
            if m:
                return m.group(1), ""
        best = w.get("best_oa_location") or {}
        if best.get("pdf_url"):
            return "", best["pdf_url"]
    return "", ""


def pdf_text(data: bytes) -> str:
    import io

    from pypdf import PdfReader

    reader = PdfReader(io.BytesIO(data))
    text = "\n".join((p.extract_text() or "") for p in reader.pages)
    return re.sub(r"-\n(?=[a-z])", "", text)


def fetch(entries: list[Entry]) -> None:
    CACHE.mkdir(exist_ok=True)
    index_path = CACHE / "index.json"
    index = json.loads(index_path.read_text(encoding="utf-8")) if index_path.exists() else {}
    for e in entries:
        if (not e.fields.get("web") and index.get(e.key, {}).get("status") == "ok"
                and (CACHE / f"{e.key}.txt").exists()):
            continue
        rec = {"title": e.title}
        if e.fields.get("web"):
            (CACHE / f"{e.key}.txt").unlink(missing_ok=True)
            rec.update(status="web page, not fetched: save it as PDF/text and pass it with --extra")
            index[e.key] = rec
            print(f"  {e.key:32s} {rec['status']}", flush=True)
            continue
        try:
            arxiv, pdf = e.arxiv, ""
            if not arxiv:
                arxiv, pdf = openalex_pdf(e)
                time.sleep(0.5)
            url = f"https://arxiv.org/pdf/{arxiv}" if arxiv else pdf
            if not url:
                rec.update(status="no open-access full text found")
            else:
                text = pdf_text(http_get(url))
                if len(text.split()) < 500:
                    rec.update(status="download too short (likely not the paper)", url=url)
                else:
                    (CACHE / f"{e.key}.txt").write_text(text, encoding="utf-8")
                    rec.update(status="ok", url=url, words=len(text.split()))
                if arxiv:
                    time.sleep(3)  # arXiv asks automated clients to wait 3 s between requests
        except Exception as exc:  # network errors, broken PDFs: record and continue
            rec.update(status=f"failed: {type(exc).__name__}: {exc}"[:200])
        index[e.key] = rec
        print(f"  {e.key:32s} {rec['status']}", flush=True)
        index_path.write_text(json.dumps(index, indent=2), encoding="utf-8")


def load_sources(extra: Path | None) -> dict[str, str]:
    src = {p.stem: p.read_text(encoding="utf-8", errors="replace") for p in CACHE.glob("*.txt")}
    if extra:
        for p in sorted(extra.rglob("*")):
            if p.suffix.lower() == ".pdf":
                src[f"extra:{p.name}"] = pdf_text(p.read_bytes())
            elif p.suffix.lower() in {".txt", ".tex", ".md"}:
                src[f"extra:{p.name}"] = p.read_text(encoding="utf-8", errors="replace")
    return src


# ---------------------------------------------------------------- matching -------------------------------------
def find_passages(words, where, sources: dict[str, str], n: int, min_words: int):
    grams: dict[tuple, set[str]] = defaultdict(set)
    for name, text in sources.items():
        toks = normalise(text)
        for i in range(len(toks) - n + 1):
            grams[tuple(toks[i:i + n])].add(name)
    # n-grams shared by 3+ unrelated sources are stock phrases ("in this paper we"), not copying
    common = {g for g, s in grams.items() if len(s) >= 3}
    hit_src: list[set[str]] = [set() for _ in words]
    for i in range(len(words) - n + 1):
        g = tuple(words[i:i + n])
        if g in grams and g not in common:
            for j in range(i, i + n):
                hit_src[j] |= grams[g]
    passages, i = [], 0
    while i < len(words):
        if not hit_src[i]:
            i += 1
            continue
        j = i
        while j < len(words) and hit_src[j]:
            j += 1
        # a passage must contain real words; runs of numbers (table rows, page numbers) are not prose
        if j - i >= min_words and sum(not w.isdigit() for w in words[i:j]) >= min_words * 2 // 3:
            srcs = set.intersection(*hit_src[i:j]) or set.union(*hit_src[i:j])
            passages.append((i, j, sorted(srcs)))
        i = j
    return passages


def is_quoted(lines: list[str]) -> bool:
    joined = " ".join(lines)
    return bool(re.search(r"``|\\enquote|\\textquote|\\begin\{quot", joined))


# ---------------------------------------------------------------- report ---------------------------------------
def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--fetch", action="store_true", help="download open-access full text of cited papers")
    ap.add_argument("--extra", type=Path, help="folder of extra sources (.pdf/.txt/.tex/.md)")
    ap.add_argument("--n", type=int, default=8, help="word n-gram length (default 8)")
    ap.add_argument("--min-words", type=int, default=12, help="shortest passage reported (default 12 words)")
    ap.add_argument("--out", type=Path, default=REPORT)
    a = ap.parse_args()

    entries = parse_bib(THESIS_DIR / "bib" / "mybib.bib")
    if a.fetch:
        print(f"Fetching open-access full text for {len(entries)} bibliography entries...")
        fetch(entries)
    sources = load_sources(a.extra)
    if not sources:
        print("No sources in .plagiarism_cache/ - run once with --fetch.", file=sys.stderr)
        return 2
    words, where, raw = thesis_tokens()
    passages = find_passages(words, where, sources, a.n, a.min_words)

    index = json.loads((CACHE / "index.json").read_text(encoding="utf-8")) if (CACHE / "index.json").exists() else {}
    matched = sum(j - i for i, j, _ in passages)
    per_src: dict[str, int] = defaultdict(int)
    for i, j, s in passages:
        for name in s:
            per_src[name] += j - i
    unquoted = []
    for i, j, s in passages:
        locs = sorted(set(where[i:j]))
        unquoted.append((i, j, s, locs, is_quoted([raw[l] for l in locs])))

    L = ["# Thesis similarity report", "",
         f"Thesis words checked: **{len(words)}** in {len({f for f, _ in where})} chapter files. "
         f"Sources compared: **{len(sources)}** full texts ({sum(1 for v in index.values() if v.get('status') == 'ok')}"
         f" of {len(entries)} cited works, plus extras). Matching: {a.n}-word sequences, passages of at least "
         f"{a.min_words} words; phrases found in 3 or more sources are ignored as stock wording.", "",
         f"**Matched passages: {len(passages)}, covering {matched} words ({100 * matched / max(len(words), 1):.2f} % of "
         f"the thesis); {sum(1 for p in unquoted if not p[4])} are not marked as quotations.**", "",
         "A matched passage is wording that also appears in a source. Inside quotation marks with a citation it is "
         "fine; otherwise rewrite it in your own words or quote and cite it. Short technical names and standard "
         "terms can also match and need no change.", ""]
    if per_src:
        L += ["## Overlap per source", "", "| Source | Matched thesis words |", "|---|---:|"]
        L += [f"| {k} | {v} |" for k, v in sorted(per_src.items(), key=lambda kv: -kv[1])]
        L.append("")
    L += ["## Passages", ""]
    if not passages:
        L += ["None found.", ""]
    for k, (i, j, s, locs, quoted) in enumerate(unquoted, 1):
        loc = ", ".join(f"{f}:{ln}" for f, ln in locs[:3]) + (" ..." if len(locs) > 3 else "")
        L += [f"{k}. `{loc}` - {j - i} words - source: {', '.join(s)}" + (" - *quoted*" if quoted else ""),
              f"   > {' '.join(words[i:j])}", ""]
    missing = {k: v["status"] for k, v in index.items() if v.get("status") != "ok"}
    if missing or not index:
        L += ["## Sources not checked", "",
              "No open-access full text was available for these entries, so the thesis was not compared with them. "
              "Put a PDF of each in a folder and rerun with `--extra <folder>` to include them.", ""]
        L += [f"- {k}: {v}" for k, v in sorted(missing.items())]
        L.append("")
    L += ["## Limits", "",
          "This is a local check, not Turnitin or the university's own system. It does not search the web, other "
          "theses or paywalled papers, and it finds copied or lightly edited wording, not paraphrased ideas. Use it "
          "to fix problems before the official check, not as a replacement for it.", ""]
    a.out.parent.mkdir(parents=True, exist_ok=True)
    a.out.write_text("\n".join(L), encoding="utf-8")
    print(f"{len(passages)} passages, {matched} of {len(words)} words "
          f"({100 * matched / max(len(words), 1):.2f} %), sources: {len(sources)}. Report: {a.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
