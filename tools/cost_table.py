"""Table 7.5 of the report (stepwise against auto) from the recorded cost-experiment trials.

    python tools/cost_table.py results_experiments/cost_20261205 [completion folders ...] [--latex]

Each trial is identified by (rep, task, mode). A trial counts once: the first folder in which it has a usable
observation wins; a later folder only fills trials that had none. Not usable = an API quota refusal (HTTP 429/413 in
`error`), which never reached the robot or ended before the answer; every other trial counts, success or failure.
Tokens, calls and latency include the server-side planner; cost uses configs/pricing.json; latency excludes rate-limit
waits (as recorded). Nothing in the trial files is changed.
"""
import argparse, json, os, sys
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from orbit_ros import pricing

PRICE = pricing.price_for(pricing.load_pricing(pricing.default_pricing_path()), "groq", "openai/gpt-oss-120b")
TASKS = [("T1_where", "T1 where am I?"), ("T2_kitchen", "T2 kitchen"), ("T3_roundtrip", "T3 round trip"),
         ("T4_redbox", "T4 red box?"), ("T5_ambiguous", "T5 ambiguous"), ("T6_bengali_kitchen", "T6 Bengali")]


def quota_failure(t):
    e = str(t.get("error") or "")
    return any(c in e for c in ("429", "413")) or "rate limit" in e.lower() or "quota" in e.lower()


def metrics(t):
    c, p = t["client_llm"], t["planner"]
    pin, pout = c["prompt_tokens"] + p["prompt_tokens"], c["completion_tokens"] + p["completion_tokens"]
    return {"calls": c["calls"] + p["llm_calls"], "tokens": pin + pout,
            "cost": (pin * PRICE["input"] + pout * PRICE["output"]) / 1e6, "lat": c["latency_s"] + p["llm_latency_s"],
            "ok": bool(t.get("success"))}


def load(folders):
    chosen, sources = {}, {}
    for f in folders:
        for line in open(os.path.join(f, "trials.jsonl"), encoding="utf-8"):
            t = json.loads(line); k = (t["rep"], t["task"], t["mode"])
            if k in chosen or quota_failure(t): continue
            chosen[k], sources[k] = t, os.path.basename(f.rstrip("/\\"))
    return chosen, sources


def table(chosen):
    rows = []
    for mode_rows in ([(tk, lab) for tk, lab in TASKS],):
        for tk, lab in mode_rows:
            for mode in ("stepwise", "auto"):
                ms = [metrics(t) for (r, task, m), t in chosen.items() if task == tk and m == mode]
                rows.append((lab, mode, ms))
    for mode in ("stepwise", "auto"):
        rows.append(("All tasks", mode, [metrics(t) for (r, task, m), t in chosen.items() if m == mode]))
    return rows


def mean(ms, k): return sum(m[k] for m in ms) / len(ms) if ms else float("nan")


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("folders", nargs="+"); ap.add_argument("--latex", action="store_true")
    a = ap.parse_args()
    chosen, sources = load(a.folders)
    print(f"{len(chosen)} usable trials; by folder: " + ", ".join(f"{f}: {list(sources.values()).count(f)}" for f in dict.fromkeys(sources.values())))
    missing = [(r, tk, m) for r in range(3) for tk, _ in TASKS for m in ("stepwise", "auto") if (r, tk, m) not in chosen]
    print("no usable observation:", missing or "none")
    for lab, mode, ms in table(chosen):
        ok = sum(m["ok"] for m in ms)
        cells = [f"{ok}/{len(ms)}", f"{mean(ms, 'calls'):.1f}", f"{mean(ms, 'tokens'):,.0f}".replace(",", "\\," if a.latex else ","),
                 f"{mean(ms, 'cost') * 1000:.2f}", f"{mean(ms, 'lat'):.2f}"]
        print((f"{lab if mode == 'stepwise' else ''} & {mode} & " + " & ".join(cells) + " \\\\") if a.latex
              else f"{lab:16} {mode:9} " + "  ".join(f"{c:>8}" for c in cells))
    tot = sum(m["tokens"] for m in (metrics(t) for t in chosen.values()))
    print(f"tokens in usable trials: {tot:,}")


if __name__ == "__main__":
    main()
