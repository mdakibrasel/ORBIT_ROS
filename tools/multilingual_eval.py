"""Multilingual command evaluation: the same five robot commands in 13 languages, planned by the real LLM planner.

    python tools/multilingual_eval.py [--providers groq,gemini] [--langs hu,tr,zh,fr] [--commands C1,C4]

Each command goes through the MCP tool preview_task (the real meta-tool planner and validator, sim=fake, the robot never
moves). The plan's steps are scored against the expected tool calls, which must appear in order with exactly the
expected arguments (extra read-only or confirming steps are allowed). Outcomes per command:
    correct      every expected call present in order with the expected arguments, the plan passed validation, and
                 the route preview is ready, or incomplete only because a step's motion (cleaning) is not modelled
    wrong_plan   a plan was produced but an expected call or argument is missing/different
    refused      the planner refused or returned no valid plan
    unavailable  the provider failed (HTTP 429/5xx, timeout): not a language result, reported separately
Tokens per command come from logs/llm_usage.db rows written during that command; cost from configs/pricing.json.
Writes results_experiments/multilingual_<stamp>/ results.jsonl and summary.json. Nothing in the robot code is changed.
"""
import argparse, json, os, sqlite3, sys, time
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT); sys.path.insert(0, os.path.join(ROOT, "tools")); os.chdir(ROOT)
from orbit_mcp_server import _Client
from orbit_ros import pricing
from token_cost_report import PROVIDER_ALIASES

# Expected calls: (tool, exact args subset). C3 accepts clean_room with the room (mode/pattern free).
EXPECT = {
    "C1": [("go_to_room", {"room": "kitchen"})],
    "C2": [("turn", {"direction": "left", "degrees": 60})],
    "C3": [("clean_room", {"room": "bedroom"})],
    "C4": [("go_to_room", {"room": "bathroom"}), ("turn", {"direction": "right", "degrees": 40})],
    "C5": [("transfer_chocolate_box", {"colour": "red", "from_table": 1, "to_table": 3})],
}
# English meaning: C1 go to the kitchen; C2 turn left 60 degrees; C3 clean the bedroom;
# C4 go to the bathroom, then turn right 40 degrees; C5 move the red box from table 1 to table 3.
COMMANDS = {
    "en": ["Go to the kitchen.", "Turn left 60 degrees.", "Clean the bedroom.",
           "Go to the bathroom, then turn right 40 degrees.", "Move the red box from table 1 to table 3."],
    "bn": ["রান্নাঘরে যাও।", "বাম দিকে ৬০ ডিগ্রি ঘোরো।", "শোবার ঘর পরিষ্কার করো।",
           "বাথরুমে যাও, তারপর ডান দিকে ৪০ ডিগ্রি ঘোরো।", "লাল বাক্সটা ১ নম্বর টেবিল থেকে ৩ নম্বর টেবিলে সরাও।"],
    "bn-en": ["kitchen e jao", "left e 60 degree ghoro", "bedroom ta clean koro",
              "bathroom e jao, tarpor right e 40 degree ghoro", "red box ta table 1 theke table 3 e niye jao"],
    "hi": ["रसोई में जाओ।", "बाईं ओर 60 डिग्री मुड़ो।", "बेडरूम साफ़ करो।",
           "बाथरूम में जाओ, फिर दाईं ओर 40 डिग्री मुड़ो।", "लाल डिब्बे को टेबल 1 से टेबल 3 पर ले जाओ।"],
    "ur": ["باورچی خانے میں جاؤ۔", "بائیں طرف 60 ڈگری مڑو۔", "سونے کا کمرہ صاف کرو۔",
           "باتھ روم میں جاؤ، پھر دائیں طرف 40 ڈگری مڑو۔", "سرخ ڈبے کو میز 1 سے میز 3 پر لے جاؤ۔"],
    "ar": ["اذهب إلى المطبخ.", "استدر إلى اليسار 60 درجة.", "نظّف غرفة النوم.",
           "اذهب إلى الحمّام، ثم استدر إلى اليمين 40 درجة.", "انقل الصندوق الأحمر من الطاولة 1 إلى الطاولة 3."],
    "hu": ["Menj a konyhába.", "Fordulj balra 60 fokot.", "Takarítsd ki a hálószobát.",
           "Menj a fürdőszobába, majd fordulj jobbra 40 fokot.", "Vidd a piros dobozt az 1-es asztalról a 3-as asztalra."],
    "tr": ["Mutfağa git.", "60 derece sola dön.", "Yatak odasını temizle.",
           "Banyoya git, sonra 40 derece sağa dön.", "Kırmızı kutuyu 1 numaralı masadan 3 numaralı masaya taşı."],
    "zh": ["去厨房。", "向左转60度。", "打扫卧室。", "去浴室，然后向右转40度。", "把红色的盒子从1号桌搬到3号桌。"],
    "fr": ["Va dans la cuisine.", "Tourne à gauche de 60 degrés.", "Nettoie la chambre.",
           "Va dans la salle de bain, puis tourne à droite de 40 degrés.", "Déplace la boîte rouge de la table 1 à la table 3."],
    "de": ["Geh in die Küche.", "Dreh dich um 60 Grad nach links.", "Putz das Schlafzimmer.",
           "Geh ins Badezimmer und dreh dich dann um 40 Grad nach rechts.", "Bring die rote Box von Tisch 1 zu Tisch 3."],
    "es": ["Ve a la cocina.", "Gira 60 grados a la izquierda.", "Limpia el dormitorio.",
           "Ve al baño y luego gira 40 grados a la derecha.", "Mueve la caja roja de la mesa 1 a la mesa 3."],
    "ja": ["キッチンに行って。", "左に60度回って。", "寝室を掃除して。",
           "浴室に行って、それから右に40度回って。", "赤い箱をテーブル1からテーブル3に移して。"],
}
UNAVAILABLE_MARKERS = ("429", "500", "502", "503", "504", "timed out", "timeout", "rate limit", "quota", "unavailable",
                       "all keys", "service unavailable")


def match(steps, expected):
    """True when the expected calls appear in order (subsequence), each with exactly the expected argument values."""
    i = 0
    for s in steps:
        if i < len(expected) and s.get("tool") == expected[i][0] and all(s.get("args", {}).get(k) == v for k, v in expected[i][1].items()):
            i += 1
    return i == len(expected)


def classify(result, expected):
    status = result.get("status")
    plan = result.get("plan") or {}
    steps = plan.get("steps") or []
    if status in ("ok",) and steps:
        previewable = result.get("ready") or result.get("preview_status") == "incomplete" and not any(
            st.get("status") == "blocked" for st in result.get("steps") or [])
        return ("correct" if match(steps, expected) and previewable else "wrong_plan"), steps
    if status in ("invalid_plan",) and steps:
        return "wrong_plan", steps
    msg = json.dumps(result, ensure_ascii=False).lower()
    if any(m in msg for m in UNAVAILABLE_MARKERS):
        return "unavailable", steps
    return "refused", steps


def last_request_id(db):
    if not os.path.exists(db): return 0
    c = sqlite3.connect(db)
    n = c.execute("select max(id) from requests").fetchone()[0] or 0
    c.close()
    return n


def usage_since(db, last_id, provider):
    """Requests of `provider` recorded after row `last_id`. Row ids, not a time window with a margin: the window counted
    a request at the end of one command again in the next one (9 Dec run: 781,464 input tokens instead of 508,385)."""
    c = sqlite3.connect(db)
    rows = c.execute("select provider, model, prompt_tokens, completion_tokens, status from requests where id > ? and provider = ?",
                     (last_id, provider)).fetchall()
    c.close()
    return rows


def cost(rows, table):
    total, unknown = 0.0, 0
    for prov, model, pin, pout, status in rows:
        if status != "ok": continue
        price = pricing.price_for(table, PROVIDER_ALIASES.get(prov, prov), model)
        if not price: unknown += 1; continue
        total += pricing.call_cost({"input_tokens": pin or 0, "output_tokens": pout or 0}, price)
    return total, unknown


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--providers", default="groq,gemini")
    ap.add_argument("--langs", default=",".join(COMMANDS))
    ap.add_argument("--commands", default=",".join(EXPECT))
    ap.add_argument("--out")
    a = ap.parse_args(argv)
    providers = [p for p in a.providers.split(",") if p]
    langs = [l for l in a.langs.split(",") if l]
    cmds = [c for c in a.commands.split(",") if c]
    stamp = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime())
    out = a.out or os.path.join("results_experiments", f"multilingual_{stamp}")
    os.makedirs(out, exist_ok=True)
    db = os.path.join(ROOT, "logs", "llm_usage.db")
    table = pricing.load_pricing(pricing.default_pricing_path())
    client = _Client([sys.executable, "orbit_mcp_server.py", "--robot", "nao", "--sim", "fake"])
    client.request("initialize", {"protocolVersion": "2025-06-18", "capabilities": {},
                                  "clientInfo": {"name": "multilingual-eval", "version": "1"}})
    client.notify("notifications/initialized")
    rec = open(os.path.join(out, "results.jsonl"), "w", encoding="utf-8")
    rows = []
    try:
        for prov in providers:
            for lang in langs:
                for cid in cmds:
                    text = COMMANDS[lang][int(cid[1:]) - 1]
                    seen = last_request_id(db)
                    t0 = time.time()
                    try:
                        resp = client.request("tools/call", {"name": "preview_task", "arguments": {"instruction": text, "provider": prov}})
                        result = json.loads(resp["result"]["content"][0]["text"])
                    except Exception as e:                       # transport failure: record it, keep going
                        result = {"status": "error", "message": f"{type(e).__name__}: {e}"}
                    t1 = time.time()
                    outcome, steps = classify(result, EXPECT[cid])
                    use = usage_since(db, seen, prov)
                    usd, unknown = cost(use, table)
                    row = {"provider": prov, "lang": lang, "command": cid, "text": text, "outcome": outcome,
                           "status": result.get("status"), "ready": result.get("ready"),
                           "preview_status": result.get("preview_status"),
                           "steps": [{"tool": s.get("tool"), "args": s.get("args")} for s in steps],
                           "message": result.get("message"), "issues": result.get("issues"),
                           "latency_s": round(t1 - t0, 1), "llm_requests": len(use),
                           "input_tokens": sum((r[2] or 0) for r in use if r[4] == "ok"),
                           "output_tokens": sum((r[3] or 0) for r in use if r[4] == "ok"),
                           "cost_usd": usd, "cost_unknown_calls": unknown}
                    rows.append(row)
                    rec.write(json.dumps(row, ensure_ascii=False) + "\n"); rec.flush()
                    print(f"{prov:6} {lang:5} {cid} {outcome:11} {row['latency_s']:6}s in {row['input_tokens']:>6} out {row['output_tokens']:>5}  "
                          f"{[s['tool'] for s in row['steps']]}", flush=True)
    finally:
        rec.close()
        client.close(wait=True)
    summary = {"stamp": stamp, "providers": providers, "langs": langs, "commands": cmds, "expect": EXPECT, "by_provider": {}}
    for prov in providers:
        pr = [r for r in rows if r["provider"] == prov]
        answered = [r for r in pr if r["outcome"] != "unavailable"]
        by_lang = {}
        for lang in langs:
            lr = [r for r in answered if r["lang"] == lang]
            by_lang[lang] = {"correct": sum(r["outcome"] == "correct" for r in lr), "answered": len(lr)}
        summary["by_provider"][prov] = {
            "commands": len(pr), "answered": len(answered), "unavailable": len(pr) - len(answered),
            "correct": sum(r["outcome"] == "correct" for r in answered),
            "wrong_plan": sum(r["outcome"] == "wrong_plan" for r in answered),
            "refused": sum(r["outcome"] == "refused" for r in answered),
            "input_tokens": sum(r["input_tokens"] for r in pr), "output_tokens": sum(r["output_tokens"] for r in pr),
            "cost_usd": sum(r["cost_usd"] for r in pr), "by_lang": by_lang}
    with open(os.path.join(out, "summary.json"), "w", encoding="utf-8") as f:
        json.dump(summary, f, ensure_ascii=False, indent=1)
    print(json.dumps({p: {k: v for k, v in s.items() if k != "by_lang"} for p, s in summary["by_provider"].items()}, indent=1))
    print("written", out)
    return summary


if __name__ == "__main__":
    main()
