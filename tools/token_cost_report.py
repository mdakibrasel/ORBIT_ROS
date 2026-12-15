"""Token use and cost of every recorded LLM call: per day, per provider/model, and per live run.

    python tools/token_cost_report.py [run folders ...] [--db logs/llm_usage.db] [--out DIR] [--latex]

Source: logs/llm_usage.db (one row per request, written by orbit_ros/quota.py from the provider's own usage fields).
Only rows with status "ok" carry tokens; refused requests (rate limit, quota, auth) are counted but cost nothing.
Cost = orbit_ros.pricing.call_cost with configs/pricing.json; a model without a price entry is reported as unknown,
never guessed. Free-tier use is not modelled: the cost is what the same tokens cost on the paid tier.

A run folder (results_experiments/<name>_<YYYYmmddTHHMMSSZ>) gets the calls made between the UTC stamp in its name
and the newest file written in it (+ 5 s). Calls from other processes in that window would also be counted, so the
report lists the pids it saw per run. File times change when a folder is copied or checked out again, so a newest file
more than a day after the stamp is refused; give the end (from the run's log) and, for overlapping runs, the process ids:
    <folder>@<YYYYmmddTHHMMSSZ>[#pid,pid]
Nothing is written to the database.
"""
import argparse, collections, datetime as dt, json, os, re, sqlite3, sys
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from orbit_ros import pricing

# quota.py records the client's short name; pricing.json uses the api_usage.csv provider names
PROVIDER_ALIASES = {"gemini": "google-gemini"}
STAMP_RE = re.compile(r"(\d{8}T\d{6}Z)")



def _rel(p):
    """Path relative to the repository, or absolute when it lies on another drive (Windows)."""
    try: return os.path.relpath(p, ROOT)
    except ValueError: return os.path.abspath(p)

def load_rows(db):
    c = sqlite3.connect(db)
    c.row_factory = sqlite3.Row
    return [dict(r) for r in c.execute("select * from requests order by t")]


def row_cost(r, table):
    price = pricing.price_for(table, PROVIDER_ALIASES.get(r["provider"], r["provider"]), r["model"])
    if r["status"] != "ok": return 0.0
    if not price: return None
    return pricing.call_cost({"input_tokens": r["prompt_tokens"] or 0, "output_tokens": r["completion_tokens"] or 0}, price)


def aggregate(rows, table, key):
    out = collections.OrderedDict()
    for r in rows:
        k = key(r)
        a = out.setdefault(k, {"requests": 0, "ok": 0, "refused": 0, "input_tokens": 0, "output_tokens": 0,
                               "cost_usd": 0.0, "cost_unknown_calls": 0, "pids": set()})
        a["requests"] += 1; a["pids"].add(r["pid"])
        if r["status"] != "ok": a["refused"] += 1; continue
        a["ok"] += 1
        a["input_tokens"] += r["prompt_tokens"] or 0; a["output_tokens"] += r["completion_tokens"] or 0
        c = row_cost(r, table)
        if c is None: a["cost_unknown_calls"] += 1
        else: a["cost_usd"] += c
    for a in out.values(): a["pids"] = sorted(p for p in a["pids"] if p is not None)
    return out


def stamp_time(text):
    return dt.datetime.strptime(text, "%Y%m%dT%H%M%SZ").replace(tzinfo=dt.timezone.utc).timestamp()


def parse_run(spec):
    """'<folder>[@<end stamp>[#pid,pid]]' -> (folder, end time or None, set of pids or None)."""
    folder, _, rest = spec.partition("@")
    end, _, pids = rest.partition("#")
    return folder.rstrip("/\\"), stamp_time(end) if end else None, {int(p) for p in pids.split(",")} if pids else None


def run_window(folder, end=None):
    m = STAMP_RE.search(os.path.basename(folder.rstrip("/\\")))
    if not m: raise ValueError(f"{folder}: no UTC stamp YYYYmmddTHHMMSSZ in the folder name")
    t0 = stamp_time(m.group(1))
    t1 = end if end is not None else max((os.path.getmtime(os.path.join(d, f)) for d, _, fs in os.walk(folder) for f in fs), default=t0)
    if end is None and t1 - t0 > 86400:
        raise ValueError(f"{folder}: newest file is more than a day after the stamp (files rewritten?); give the end as "
                         f"<folder>@<YYYYmmddTHHMMSSZ>")
    return t0, t1 + 5.0


def day(r): return dt.datetime.fromtimestamp(r["t"], dt.timezone.utc).strftime("%Y-%m-%d")


def model_key(r): return f'{r["provider"]} {r["model"]}'


def fmt(a): return (f'{a["ok"]:>4} ok {a["refused"]:>3} refused  in {a["input_tokens"]:>8,} out {a["output_tokens"]:>7,}  '
                    f'USD {a["cost_usd"]:.4f}' + (f'  (+{a["cost_unknown_calls"]} calls without price)' if a["cost_unknown_calls"] else ""))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("runs", nargs="*", help="results_experiments/<run>_<stamp> folders to attribute calls to")
    ap.add_argument("--db", default=os.path.join(ROOT, "logs", "llm_usage.db"))
    ap.add_argument("--pricing", default=pricing.default_pricing_path())
    ap.add_argument("--out", help="write token_cost.json and token_cost.md here")
    ap.add_argument("--latex", action="store_true", help="also print the per-run rows as LaTeX")
    a = ap.parse_args(argv)
    table = pricing.load_pricing(a.pricing)
    rows = load_rows(a.db)
    rep = {"db": _rel(a.db), "pricing": _rel(a.pricing), "currency": table["currency"],
           "note": "paid-tier price applied to every ok call; refused calls cost nothing",
           "by_model": aggregate(rows, table, model_key), "by_day": aggregate(rows, table, day),
           "total": aggregate(rows, table, lambda r: "all")["all"] if rows else None, "runs": collections.OrderedDict()}
    for f in a.runs:
        f, end, pids = parse_run(f)
        t0, t1 = run_window(f, end)
        sel = [r for r in rows if t0 <= r["t"] <= t1 and (pids is None or r["pid"] in pids)]
        agg = aggregate(sel, table, model_key)
        rep["runs"][os.path.basename(f.rstrip("/\\"))] = {"window_utc": [dt.datetime.fromtimestamp(x, dt.timezone.utc).isoformat() for x in (t0, t1)],
                                                         "by_model": agg}
    lines = [f'# LLM token use and cost ({rep["db"]}, prices {rep["pricing"]})', "", rep["note"], "", "## By model"]
    lines += [f"- {k}: {fmt(v)}" for k, v in rep["by_model"].items()]
    lines += ["", "## By day (UTC)"] + [f"- {k}: {fmt(v)}" for k, v in rep["by_day"].items()]
    if rep["total"]: lines += ["", f'**Total**: {fmt(rep["total"])}']
    if rep["runs"]:
        lines += ["", "## Per run"]
        for k, v in rep["runs"].items():
            lines.append(f"- {k} ({v['window_utc'][0][:19]} to {v['window_utc'][1][11:19]})")
            lines += [f"  - {m}: {fmt(x)}  pids {x['pids']}" for m, x in v["by_model"].items()] or ["  - no LLM calls in this window"]
    text = "\n".join(lines)
    print(text)
    if a.latex:
        for k, v in rep["runs"].items():
            for m, x in v["by_model"].items():
                print(f"{k.replace('_', chr(92) + '_')} & {m.split()[-1]} & {x['ok']} & {x['input_tokens']:,} & {x['output_tokens']:,} & {1000 * x['cost_usd']:.2f} \\\\")
    if a.out:
        os.makedirs(a.out, exist_ok=True)
        with open(os.path.join(a.out, "token_cost.json"), "w", encoding="utf-8") as fh: json.dump(rep, fh, indent=1)
        with open(os.path.join(a.out, "token_cost.md"), "w", encoding="utf-8") as fh: fh.write(text + "\n")
    return rep


if __name__ == "__main__":
    main()
