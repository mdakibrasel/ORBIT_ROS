"""Per-command report of a live all-commands sweep (tools/live/all_commands_live.py output).

    python tools/live/sweep_report.py results_live/allcmds_<ts>
Writes <dir>/SWEEP_REPORT.md: one row per command (valid calls ok/total, invalid inputs handled/total, state checks), then
every valid call that failed, every invalid input that was not rejected, and every state check, with the tool's own reply.
An invalid input counts as handled when the call raised a validation error, returned is_error, or returned a status of
error / rejected / refused / vetoed, or (validate_plan) admissible: false.
"""
import json, os, sys
from collections import OrderedDict

HANDLED = ("error", "rejected", "refused", "vetoed", "deferred")


def handled(row):
    if not row.get("call_ok") or row.get("is_error"): return True
    if row.get("status") in HANDLED: return True
    return '"admissible": false' in (row.get("payload_head") or "")


def main():
    d = sys.argv[1]
    data = json.load(open(os.path.join(d, "results.json"), encoding="utf-8"))
    rows, summ = data["results"], data["summary"]
    per = OrderedDict()
    for r in rows:
        c = per.setdefault(r["command"], {"v": 0, "v_ok": 0, "i": 0, "i_ok": 0, "chk": 0, "chk_ok": 0})
        if r["kind"] == "valid":
            c["v"] += 1; c["v_ok"] += int(bool(r.get("call_ok")) and not r.get("is_error"))
        elif r["kind"] == "invalid":
            c["i"] += 1; c["i_ok"] += int(handled(r))
    checks = [r for r in rows if r["kind"] == "verify"]
    failed_checks = set(summ.get("failed_verify_checks") or [])
    out = [f"# Sweep report: `{d}`\n", "Summary from the sweep itself:\n", "```json", json.dumps(summ, indent=1), "```\n",
           f"Commands: {len(per)}; valid calls {sum(c['v'] for c in per.values())} "
           f"(ok {sum(c['v_ok'] for c in per.values())}); invalid inputs {sum(c['i'] for c in per.values())} "
           f"(handled {sum(c['i_ok'] for c in per.values())}); state checks {len(checks)} (failed {len(failed_checks)}).\n",
           "| # | Command | Valid ok / total | Invalid handled / total |", "|---|---|---|---|"]
    for n, (name, c) in enumerate(per.items(), 1):
        out.append(f"| {n} | `{name}` | {c['v_ok']}/{c['v']} | {c['i_ok']}/{c['i']} |")
    out.append("\n## Valid calls that did not succeed\n")
    for r in rows:
        if r["kind"] == "valid" and not (r.get("call_ok") and not r.get("is_error")):
            out.append(f"- `{r['command']}` {json.dumps(r['args'], ensure_ascii=False)}: status `{r.get('status')}`, "
                       f"error `{r.get('error')}`; reply: `{(r.get('payload_head') or '')[:300]}`")
    out.append("\n## Invalid inputs that were not rejected\n")
    bad = [r for r in rows if r["kind"] == "invalid" and not handled(r)]
    out += [f"- `{r['command']}` {json.dumps(r['args'], ensure_ascii=False)} ({r.get('note')}): `{(r.get('payload_head') or '')[:200]}`" for r in bad] or ["- none"]
    out.append("\n## Invalid inputs and how each was handled\n")
    for r in rows:
        if r["kind"] == "invalid":
            how = r.get("error") or r.get("status") or ("admissible: false" if "admissible" in (r.get("payload_head") or "") else "?")
            out.append(f"- `{r['command']}` {json.dumps(r['args'], ensure_ascii=False)} ({r.get('note')}): {str(how)[:160]}")
    out.append("\n## State checks\n")
    for r in checks:
        out.append(f"- `{r['command']}` ({r.get('note')}): status `{r.get('status')}`; `{(r.get('payload_head') or '')[:200]}`")
    with open(os.path.join(d, "SWEEP_REPORT.md"), "w", encoding="utf-8") as f: f.write("\n".join(out) + "\n")
    print(os.path.join(d, "SWEEP_REPORT.md"))


if __name__ == "__main__":
    main()
