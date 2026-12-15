"""Compare the text of a thesis PDF with the DOCX made from it.

The PDF text comes from pdftotext (MiKTeX/poppler), the DOCX text from the
<w:t> runs of every story in the package. Both are reduced to a sequence of
words (Unicode NFKC, ligatures and hyphenation undone, punctuation dropped,
lower case) and aligned with difflib. The report lists the share of PDF words
found in the DOCX in order, every differing span, and the embedded images.

    python tools/compare_pdf_docx.py thesis.pdf thesis.docx [--json out.json]

Tables and diagrams are read in a different order by the two extractors
(pdftotext reads table columns, Word reads rows), so the ordered diff shows
moved text; the multiset comparison ("missing"/"added" words) is the measure
of content that is really absent or extra. Exit code 0 when both are empty.
"""
import argparse
import difflib
import json
import re
import subprocess
import sys
import unicodedata
import zipfile

LIG = {"ﬀ": "ff", "ﬁ": "fi", "ﬂ": "fl", "ﬃ": "ffi", "ﬄ": "ffl"}


def words(text):
    text = unicodedata.normalize("NFKC", text)
    for a, b in LIG.items():
        text = text.replace(a, b)
    text = re.sub(r"-\s*\n\s*", "", text)          # words split over lines
    text = text.replace("’", "'").replace("‘", "'")
    text = text.lower()
    return re.findall(r"[a-z]+|[0-9]+", text)


def pdf_text(path):
    out = subprocess.run(["pdftotext", "-enc", "UTF-8", path, "-"], capture_output=True, check=True)
    return out.stdout.decode("utf-8", "replace")


def docx_text(path):
    parts = []
    with zipfile.ZipFile(path) as z:
        names = [n for n in z.namelist() if re.match(r"word/(document|footnotes|endnotes|header\d*|footer\d*)\.xml$", n)]
        names.sort(key=lambda n: (n != "word/document.xml", n))
        for n in names:
            xml = z.read(n).decode("utf-8")
            xml = re.sub(r"</w:p>", "\n", xml)
            xml = re.sub(r"<w:tab/>", " ", xml)
            xml = re.sub(r"<w:br[^>]*/>", "\n", xml)
            runs = re.findall(r"<w:t(?: [^>]*)?>([^<]*)</w:t>|(\n)", xml)
            parts.append("".join(a or b for a, b in runs))
        media = [n for n in z.namelist() if n.startswith("word/media/")]
    import html
    return html.unescape("\n".join(parts)), media


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("pdf"); ap.add_argument("docx"); ap.add_argument("--json")
    a = ap.parse_args()
    pw = words(pdf_text(a.pdf))
    dtext, media = docx_text(a.docx)
    dw = words(dtext)
    sm = difflib.SequenceMatcher(None, pw, dw, autojunk=False)
    matched = sum(b.size for b in sm.get_matching_blocks())
    diffs = []
    for tag, i1, i2, j1, j2 in sm.get_opcodes():
        if tag == "equal":
            continue
        diffs.append({"op": tag, "pdf": " ".join(pw[i1:i2])[:300], "docx": " ".join(dw[j1:j2])[:300],
                      "pdf_at": i1, "n_pdf": i2 - i1, "n_docx": j2 - j1})
    # page numbers and running heads differ by layout only: spans of digits alone
    substantive = [d for d in diffs if not (re.fullmatch(r"[0-9 ]*", d["pdf"]) and re.fullmatch(r"[0-9 ]*", d["docx"]))]
    from collections import Counter
    cp, cd = Counter(pw), Counter(dw)
    only_pdf, only_docx = cp - cd, cd - cp
    rep = {"pdf_words": len(pw), "docx_words": len(dw), "matched_in_order": matched,
           "pdf_coverage": round(matched / max(1, len(pw)), 5), "docx_coverage": round(matched / max(1, len(dw)), 5),
           "diff_spans": len(diffs), "substantive_spans": len(substantive),
           "words_missing_from_docx": sum(d["n_pdf"] for d in substantive),
           "words_added_in_docx": sum(d["n_docx"] for d in substantive),
           "docx_images": len(media),
           "multiset_missing_from_docx": sum(only_pdf.values()), "multiset_added_in_docx": sum(only_docx.values()),
           "missing_words": dict(only_pdf.most_common()), "added_words": dict(only_docx.most_common()),
           "spans": substantive}
    print(json.dumps({k: v for k, v in rep.items() if k not in ("spans", "missing_words", "added_words")}, indent=1))
    print("missing from DOCX (word: count):", dict(only_pdf.most_common(60)))
    print("added in DOCX (word: count):", dict(only_docx.most_common(60)))
    for d in substantive[:80]:
        print(f"- {d['op']:7s} @{d['pdf_at']}: PDF[{d['pdf']}]  DOCX[{d['docx']}]")
    if len(substantive) > 80:
        print(f"... {len(substantive) - 80} more spans")
    if a.json:
        json.dump(rep, open(a.json, "w", encoding="utf-8"), indent=1)
    return 0 if not only_pdf and not only_docx else 1


if __name__ == "__main__":
    sys.exit(main())
