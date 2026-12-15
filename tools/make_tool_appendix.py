"""Generate the thesis appendix that lists every MCP tool and every command-line program, with the live evidence.

    python tools/make_tool_appendix.py            -> docs/report/content/tool_reference.tex

Tool names and descriptions come from the running server's own tools/list (sim=fake, nothing moves), so the table
cannot drift from the code. The evidence column is the newest live all-commands sweep (results_live/allcmds_*/
results.json) in which the tool had a valid call that succeeded; "none recorded" when no sweep has one. The program
list is fixed below, each entry with the file it runs, and is checked to exist.
"""
import glob, json, os, re, sys
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT); os.chdir(ROOT)
OUT = os.path.join("docs", "report", "content", "tool_reference.tex")
STAMP_RE = re.compile(r"(\d{4})(\d{2})(\d{2})T\d{6}Z")
MONTHS = ["January", "February", "March", "April", "May", "June", "July", "August", "September", "October", "November", "December"]

# (program, what it is for). Each path must exist.
PROGRAMS = [
    ("orbit_mcp_server.py", "MCP server: owns the robot session and serves all robot tools over stdio to any MCP client, such as VS Code."),
    ("orbit_chat.py", "Typed multilingual chat with the robot through a language model (Groq or Gemini)."),
    ("voice_chat.py", "Spoken chat: Whisper transcription, the same conversation pipeline, spoken answers."),
    ("orbit_dashboard.py", "Browser dashboard with the live robot state, map and task log."),
    ("orbit_webots.py", "Starts and checks the Webots house world and the extern controller connection."),
    ("check_env.py", "Checks Python, Webots, packages and which provider keys are configured."),
    ("gemini_mcp_autonomous.py", "Gemini plans a short movement or cleaning task over MCP, runs it with an allowlist, and summarises it in Bengali."),
    ("gemini_mcp_readonly.py", "Gemini summarises read-only robot telemetry (pose, status, capabilities, house)."),
    ("groq_mcp_autonomous.py", "One instruction to one robot tool: deterministic routing for clear room and turn commands, Groq otherwise."),
    ("tools/token_cost_report.py", "Tokens and cost of every logged LLM call per model, day and live run (configs/pricing.json)."),
    ("tools/multilingual_eval.py", "The five reference commands in 13 languages through the real planner, scored against the expected calls."),
    ("tools/live/multilingual_live.py", "Live Hungarian, Chinese, French and Turkish commands in Webots, checked by the Supervisor pose."),
    ("tools/live/all_commands_live.py", "Live sweep of every MCP tool with valid and invalid arguments."),
    ("tools/live/plan_repair_live.py", "Live plan repair: the scene changes during a plan and the executor must replan."),
    ("tools/live/speed_benchmark_live.py", "Live gait speed benchmark (turn and side-step time scales, real-time factor)."),
    ("tools/cost_experiment.py", "Stepwise against plan-and-execute token cost experiment."),
    ("tools/vision/eval_detector.py", "Evaluates the object detectors on the house image dataset."),
    ("tools/screenshots_index.py", "Rebuilds the index of the central screenshots folder."),
]


def tex(s):
    s = str(s)
    for a, b in (("\\", r"\textbackslash{}"), ("&", r"\&"), ("%", r"\%"), ("$", r"\$"), ("#", r"\#"), ("_", r"\_"),
                 ("{", r"\{"), ("}", r"\}"), ("~", r"\textasciitilde{}"), ("^", r"\textasciicircum{}")):
        s = s.replace(a, b)
    return s.replace("\\textbackslash\\{\\}", r"\textbackslash{}")


def first_sentence(text, limit=170):
    text = " ".join(str(text).split())
    m = re.match(r"(.+?[.!?])(\s|$)", text)
    s = m.group(1) if m else text
    return s if len(s) <= limit else s[:limit - 3].rsplit(" ", 1)[0] + "..."


def server_tools():
    from orbit_mcp_server import _Client
    c = _Client([sys.executable, "orbit_mcp_server.py", "--robot", "nao", "--sim", "fake"])
    try:
        c.request("initialize", {"protocolVersion": "2025-06-18", "capabilities": {}, "clientInfo": {"name": "appendix", "version": "1"}})
        c.notify("notifications/initialized")
        return sorted(c.request("tools/list")["result"]["tools"], key=lambda t: t["name"])
    finally:
        c.close(wait=True)


def live_evidence():
    """tool -> (date text, folder) of the newest sweep with a successful valid call."""
    best = {}
    for f in sorted(glob.glob(os.path.join("results_live", "allcmds_*", "results.json"))):
        m = STAMP_RE.search(f)
        if not m: continue
        key = m.group(0)
        try:
            rows = json.load(open(f, encoding="utf-8")).get("results") or []
        except (OSError, ValueError):
            continue
        for r in rows:
            if r.get("kind") == "valid" and r.get("call_ok") and not r.get("is_error"):
                name = r.get("command")
                if name and (name not in best or best[name][0] < key):
                    y, mo, d = m.groups()
                    best[name] = (key, f"{int(d)}~{MONTHS[int(mo) - 1][:3]}", os.path.basename(os.path.dirname(f)))
    return best


def build(tools, evidence):
    n_ev = sum(1 for t in tools if t["name"] in evidence)
    lines = [
        "% Generated by tools/make_tool_appendix.py from the server's tools/list and results_live/allcmds_*; do not edit by hand.",
        r"\section{All MCP tools}\label{app:tools}",
        f"The server advertises {len(tools)} tools. Table~\\ref{{tab:alltools}} lists each one with the first sentence of the "
        "description the language model sees, and the date of the newest live all-commands sweep in which the tool had a "
        f"valid call that succeeded ({n_ev} of {len(tools)} tools). ``none recorded'' means no sweep so far has such a call; "
        "it does not mean that the tool is broken, and the unit tests cover every tool offline.",
        r"{\small",
        r"\begin{longtable}{@{}p{0.27\textwidth}p{0.56\textwidth}p{0.11\textwidth}@{}}",
        r"\caption{Every MCP tool of the ORBIT server with its live sweep evidence}\label{tab:alltools}\\",
        r"\toprule Tool & What it does & Live OK \\ \midrule \endfirsthead",
        r"\toprule Tool & What it does & Live OK \\ \midrule \endhead",
        r"\bottomrule \endfoot",
    ]
    for t in tools:
        ev = evidence.get(t["name"])
        lines.append(f"\\texttt{{{tex(t['name'])}}} & {tex(first_sentence(t.get('description', '')))} & {ev[1] if ev else 'none recorded'} \\\\")
    lines += [r"\end{longtable}", "}", "",
              r"\section{Programs}\label{app:programs}",
              "Table~\\ref{tab:programs} lists the programs a user or an experiment starts directly.",
              r"{\small",
              r"\begin{longtable}{@{}p{0.36\textwidth}p{0.6\textwidth}@{}}",
              r"\caption{Programs of the repository}\label{tab:programs}\\",
              r"\toprule Program & Purpose \\ \midrule \endfirsthead",
              r"\toprule Program & Purpose \\ \midrule \endhead",
              r"\bottomrule \endfoot"]
    for path, what in PROGRAMS:
        lines.append(f"\\texttt{{{tex(path)}}} & {tex(what)} \\\\")
    lines += [r"\end{longtable}", "}", ""]
    return "\n".join(lines)


def main():
    missing = [p for p, _ in PROGRAMS if not os.path.exists(p)]
    if missing: raise SystemExit(f"listed programs do not exist: {missing}")
    tools = server_tools()
    text = build(tools, live_evidence())
    with open(OUT, "w", encoding="utf-8", newline="\n") as f: f.write(text)
    print(f"wrote {OUT}: {len(tools)} tools")


if __name__ == "__main__":
    main()
