"""Check an LLM provider before a live run: one minimal real request (or the model list), its latency and token usage,
and the quota the provider reports. No robot, no simulator. Never prints a key.

    python tools/llm_check.py [--provider groq] [--model ID]
    python tools/llm_check.py --provider groq --list-models
    python tools/llm_check.py --provider groq --all-keys     one request per configured key (GROQ_API_KEY, _2, _3 ...)
    python tools/llm_check.py --provider groq --failover     a deliberately invalid key first: the real provider rejects
                                                             it and the client must continue with the configured keys
"""
import argparse, json, os, sys, time, urllib.error, urllib.request
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from orbit_ros import monitor, quota
from orbit_ros.env_config import load_env
from orbit_ros.llm import BASE_URLS, KEY_VARS

BASE_URLS = dict(BASE_URLS, gemini="https://generativelanguage.googleapis.com/v1beta/openai")
KEY_VARS = dict(KEY_VARS, gemini="GEMINI_API_KEY")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--provider", default="groq", choices=sorted(BASE_URLS))
    ap.add_argument("--model", default=None)
    ap.add_argument("--list-models", action="store_true")
    ap.add_argument("--all-keys", action="store_true")
    ap.add_argument("--failover", action="store_true")
    a = ap.parse_args(argv)
    load_env()
    monitor.setup("llm-check", summary=False)
    log = monitor.get("llm")
    if a.all_keys or a.failover:
        return check_keys(a, log)
    key = os.getenv(KEY_VARS[a.provider], "")
    if not key:
        log.error("no API key: set %s in .env", KEY_VARS[a.provider]); return 3
    base = (os.getenv(a.provider.upper() + "_BASE_URL") or BASE_URLS[a.provider]).rstrip("/")
    headers = {"Authorization": "Bearer " + key, "Content-Type": "application/json", "User-Agent": "orbit-llm-check"}
    if a.list_models:
        with urllib.request.urlopen(urllib.request.Request(base + "/models", headers=headers), timeout=30) as r:
            for m in sorted(x.get("id", "") for x in json.loads(r.read().decode()).get("data", [])): print(m)
        return 0
    model = a.model or os.getenv(a.provider.upper() + "_MODEL", "")
    if not model:
        log.error("no model: set %s_MODEL in .env or pass --model", a.provider.upper()); return 3
    body = json.dumps({"model": model, "messages": [{"role": "user", "content": "Reply with the single word READY."}],
                       "temperature": 0, "max_tokens": 64}).encode()
    t0 = time.perf_counter()
    try:
        with urllib.request.urlopen(urllib.request.Request(base + "/chat/completions", data=body, headers=headers, method="POST"), timeout=60) as r:
            reply, rh = json.loads(r.read().decode()), dict(r.headers)
    except urllib.error.HTTPError as e:
        info = quota.record_error(a.provider, model, e.code, e.read().decode(errors="replace")[:400], dict(e.headers or {}), operation="llm_check")
        for line in quota.status_lines(a.provider, model, keys=quota.configured_key_ids(a.provider) or None): log.info(line)
        print(f"NOT READY: {info['reason']}")
        return 2
    except (urllib.error.URLError, TimeoutError, ConnectionError) as e:
        quota.record_error(a.provider, model, None, str(e), operation="llm_check")
        print(f"NOT READY: {e}")
        return 2
    dt = time.perf_counter() - t0
    u = reply.get("usage") or {}
    quota.record(a.provider, model, u.get("prompt_tokens"), u.get("completion_tokens"), u.get("total_tokens"), dt, rh, operation="llm_check")
    text = ((reply.get("choices") or [{}])[0].get("message") or {}).get("content", "")
    print(f"READY: {a.provider}/{model} answered {text.strip()[:40]!r} in {dt:.2f} s; tokens in {u.get('prompt_tokens')} out {u.get('completion_tokens')}")
    print("rate-limit headers reported:", ", ".join(sorted(k for k in rh if k.lower().startswith("x-ratelimit"))) or "none")
    for line in quota.status_lines(a.provider, model, keys=quota.configured_key_ids(a.provider) or None): print(line)
    return 0


def check_keys(a, log):
    from orbit_ros.keyring import KeyRing
    from orbit_ros.llm import OpenAICompatClient
    model = a.model or os.getenv(a.provider.upper() + "_MODEL", "")
    ring = KeyRing(a.provider, KEY_VARS[a.provider], model=model)
    if not len(ring):
        log.error("no API key: set %s in .env", KEY_VARS[a.provider]); return 3
    print(f"{len(ring)} key(s) configured for {a.provider}: " + ", ".join(ring.label(s) for s in ring.slots))
    rc = 0
    if a.all_keys:
        for slot in ring.slots:
            c = OpenAICompatClient(a.provider, model, max_output_tokens=512, max_retries=0, json_mode=False, min_interval=0,
                                   reasoning_effort="low")
            c.keys = KeyRing(a.provider, KEY_VARS[a.provider], keys=[slot["key"]], ids=[slot["id"]], model=model)
            try:
                c.complete("Reply with the single word READY.", tag="key_check")
                ev = c.usage_events[-1]
                print(f"  {ring.label(slot)}: READY in {ev['latency_s']:.2f} s, tokens in {ev['input_tokens']} out {ev['output_tokens']}")
            except RuntimeError as e:
                rc = 2; print(f"  {ring.label(slot)}: NOT READY: {e}")
    if a.failover:
        c = OpenAICompatClient(a.provider, model, max_output_tokens=512, max_retries=1, json_mode=False, min_interval=0,
                               reasoning_effort="low")
        bogus = "invalid-test-key-" + os.urandom(6).hex()
        c.keys = KeyRing(a.provider, KEY_VARS[a.provider], keys=[bogus] + [s["key"] for s in ring.slots],
                         ids=[f"{a.provider}#test-invalid"] + [s["id"] for s in ring.slots], model=model)
        try:
            c.complete("Reply with the single word READY.", tag="failover_check")
            st = c.keys.status()
            print(f"FAILOVER OK: {st[0]['id']} (invalid test key) -> {st[0]['state']} ({st[0]['reason']}); "
                  f"answered by {c.key_id} after {c.usage_events[-1]['attempts']} attempt(s)")
        except RuntimeError as e:
            rc = 2; print(f"FAILOVER FAILED: {e}")
    for line in quota.status_lines(a.provider, model, keys=quota.configured_key_ids(a.provider) or None): print(line)
    return rc


if __name__ == "__main__":
    sys.exit(main())
