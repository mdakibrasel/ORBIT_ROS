# humanize_check

A checker for the style rules in this project, so a chapter can be tested before it is
compiled instead of read from top to bottom every time. It looks at LaTeX and Markdown
prose and lists sentences that break the voice rules.

It is not an AI detector and it does not produce a score. The university treats
detectors as unreliable, and the compliant answer to a question about AI use is the
AI-use declaration, not a rewritten sentence. What the tool gives you is a short list
of things to fix by hand: an em dash, a stock word, a 40-word sentence, an American
spelling.

`tools/humanize_check.py`, standard library only, Python 3.10 or newer.

## Use

```powershell
# one chapter or one folder
python tools/humanize_check.py docs/report/content/results.tex
python tools/humanize_check.py docs/report/content

# a Markdown report, written as a file
python tools/humanize_check.py docs/report/content --format md > HUMANIZE.md

# fail a build when a hard rule is broken
python tools/humanize_check.py docs/report/content --strict

# delete the fillers that carry no meaning, then report the rest
python tools/humanize_check.py docs/report/content --fix
```

| Option | Effect |
| --- | --- |
| `paths` | files or folders, default the current folder |
| `--format text\|md\|json` | console output, a Markdown table, or JSON for a script |
| `--fix` | deletes only the meaningless fillers and capitalises what follows |
| `--strict` | exit code 1 when at least one error remains, for CI |
| `--max-sentence N` | sentence limit, default 35 words |
| `--min-opener N` | repeated opener threshold, default 4 |
| `--exclude GLOB` | skip a pattern, repeatable |
| `--quiet-info` | hide the info findings |
| `--list-rules` | print the rule list |

Exit code is 0 unless `--strict` is given and an error is left.

## Rules

| Severity | Rule | What it finds |
| --- | --- | --- |
| error | `em-dash` | `---` or an em dash character in prose; an en dash in a range or compound is fine |
| error | `straight-quotes` | `"..."` in LaTeX instead of ``` ``...'' ``` |
| error | `number-unit` | a plain space between a number and its unit, `291 minutes` |
| warn | `serial-comma` | `, and` after two or more commas: list item or two clauses? |
| warn | `stock-word` | crucial, pivotal, seamless, leverage, showcase, delve, comprehensive |
| warn | `filler-opener` | Taken together, In conclusion, Furthermore, Moreover, Additionally |
| warn | `ornamental-adverb` | remarkably, interestingly, importantly, critically |
| warn | `long-sentence` | more than 35 words, captions excepted |
| warn | `us-spelling` | color, behavior, organize, analyze, center, modeling, artifact |
| warn | `first-person-plural` | we and our, where the report says I |
| warn | `not-only-but` | the "not only ... but also" construction |
| info | `repeated-opener` | the same two opening words four or more times in a file |

Prose is checked after masking what an editor must not touch: comments, TikZ,
listings, verbatim blocks, tabular bodies, inline and display maths, `\texttt`
literals, citations, cross-references, figure paths, `\lstset` and `\hypersetup`
arguments, Markdown tables and Markdown horizontal rules. Numbers, units and
quotation marks are never rewritten. An en dash (`--` in LaTeX, `8--16`) is correct
typography in a range and is not reported.

`--fix` deletes six fillers that add no meaning: `Taken together,`, `In conclusion,`,
`In summary,`, `Put simply,`, `Needless to say,` and `It is important to note that`
(with the `it should be noted` and `it is worth noting` variants). Connectives such as
`Furthermore` and `Moreover` are reported and never deleted, because the reader needs
the relation they express; replacing one is an editing decision, not a substitution.
Oxford commas are reported, not removed, because the sentence has to be reread to tell
a list from two clauses.

## Workflow for the thesis

1. `python tools/humanize_check.py docs/report/content --strict` and fix the errors.
2. Read the warnings, which need a decision each. The serial-comma list is mostly
   clause joins and is usually left alone.
3. Edit `docs/report/content/*.tex`, never `Final_Report/thesis_source/`, which the
   build recreates from the source every time.
4. Check that nothing protected moved:
   `python ~/.claude/skills/academic-humanise/scripts/tex_guard.py <original> <revised>`
5. `python tools/build_final_report.py` and read `Final_Report/BUILD_RECORD.json`. The
   build runs this checker over `docs/report/content` itself and fails on any
   error-level finding, so a chapter with an em dash or a bare `291 minutes` cannot
   reach the PDF.

## Limits

- The serial-comma rule is a heuristic. It asks a question, it does not give an answer.
- The spelling list covers the words that appear in this project's text, not a full
  British/American dictionary. Technical terms such as `initialize` are left alone.
- Hungarian text is checked only for long sentences and units; the word lists are
  English.
- Generated files are skipped: `tool_reference.tex` and anything whose first lines say
  "generated by" or "do not edit by hand".
- A clean run means the mechanics are clean. It says nothing about whether the claims
  are true or the evidence is labelled, which is what `docs/report` and the fix log are
  for.
