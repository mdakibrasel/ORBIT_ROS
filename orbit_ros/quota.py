"""LLM token usage and provider quota tracking, shown through orbit_ros.monitor.

Every LLM request is recorded (provider, model, input/output/total tokens, latency, outcome, trial/task/operation) in a
SQLite store that survives restarts (logs/llm_usage.db, or ORBIT_USAGE_DB). Limits are only ever taken from the provider:
the x-ratelimit-* response headers and the text of HTTP 429 replies. A limit the user sets in ORBIT_QUOTA_LIMITS is shown
as "configured". Without either, the status says QUOTA DATA UNAVAILABLE and only local counts are given.

    python -m orbit_ros.quota            usage and quota per provider/model, per trial and per task, provider switches
"""
import contextlib, contextvars, hashlib, json, os, re, sqlite3, sys, threading, time
from contextlib import contextmanager

from orbit_ros import monitor

DB_PATH = os.environ.get("ORBIT_USAGE_DB") or os.path.join(monitor.LOG_DIR, "llm_usage.db")
UNAVAILABLE = "QUOTA DATA UNAVAILABLE"
_lock = threading.Lock()
_ctx = contextvars.ContextVar("orbit_llm_attribution", default={})
_warned = set()

# What the generic x-ratelimit-*-requests / -tokens headers count, per provider (from the providers' rate-limit docs).
# Unknown providers keep the window unnamed rather than guessed.
HEADER_WINDOWS = {"groq": {"requests": "day", "tokens": "minute"}, "openai": {"requests": "minute", "tokens": "minute"},
                  "openrouter": {"requests": "interval", "tokens": None}}

_SCHEMA = """
CREATE TABLE IF NOT EXISTS requests(id INTEGER PRIMARY KEY AUTOINCREMENT, t REAL NOT NULL, provider TEXT, model TEXT,
  prompt_tokens INTEGER, completion_tokens INTEGER, total_tokens INTEGER, estimated INTEGER DEFAULT 0, latency_s REAL,
  status TEXT, http_code INTEGER, reason TEXT, trial TEXT, task TEXT, operation TEXT, pid INTEGER, key_id TEXT);
CREATE INDEX IF NOT EXISTS ix_req ON requests(provider, model, t);
CREATE TABLE IF NOT EXISTS limits(provider TEXT, model TEXT, unit TEXT, window TEXT, lim INTEGER, remaining INTEGER,
  used INTEGER, reset_at REAL, source TEXT, t REAL, key_id TEXT DEFAULT '', PRIMARY KEY(provider, model, unit, window, key_id));
CREATE TABLE IF NOT EXISTS switches(id INTEGER PRIMARY KEY AUTOINCREMENT, t REAL, from_provider TEXT, from_model TEXT,
  to_provider TEXT, to_model TEXT, reason TEXT, trial TEXT, during_experiment INTEGER);
"""


@contextlib.contextmanager
def _conn():
    con = _db()
    try: yield con
    finally: con.close()


def _db():
    os.makedirs(os.path.dirname(DB_PATH) or ".", exist_ok=True)
    con = sqlite3.connect(DB_PATH, timeout=10)
    con.executescript(_SCHEMA)
    _migrate(con)
    return con


def _migrate(con):
    """Stores made before per-key tracking (6 Dec 2026): add key_id, keeping every row."""
    if "key_id" not in [r[1] for r in con.execute("PRAGMA table_info(requests)")]:
        con.execute("ALTER TABLE requests ADD COLUMN key_id TEXT")
    if "key_id" not in [r[1] for r in con.execute("PRAGMA table_info(limits)")]:
        con.executescript("""ALTER TABLE limits RENAME TO limits_before_keys;
CREATE TABLE limits(provider TEXT, model TEXT, unit TEXT, window TEXT, lim INTEGER, remaining INTEGER, used INTEGER,
  reset_at REAL, source TEXT, t REAL, key_id TEXT DEFAULT '', PRIMARY KEY(provider, model, unit, window, key_id));
INSERT INTO limits SELECT provider, model, unit, window, lim, remaining, used, reset_at, source, t, '' FROM limits_before_keys;
DROP TABLE limits_before_keys;""")
    con.commit()


# ---------------------------------------------------------------------------------------------------- attribution
def attribution():
    a = dict(_ctx.get())
    for key, env in (("trial", "ORBIT_TRIAL_ID"), ("task", "ORBIT_TASK_ID")):
        if not a.get(key) and os.environ.get(env):
            a[key] = os.environ[env]
    return a


@contextmanager
def attribute(**fields):
    """Attribute LLM requests made inside the block to a trial, task or operation. trial/task also reach child processes."""
    token = _ctx.set({**_ctx.get(), **{k: v for k, v in fields.items() if v is not None}})
    saved = {env: os.environ.get(env) for env in ("ORBIT_TRIAL_ID", "ORBIT_TASK_ID")}
    for key, env in (("trial", "ORBIT_TRIAL_ID"), ("task", "ORBIT_TASK_ID")):
        if fields.get(key) is not None:
            os.environ[env] = str(fields[key])
    try:
        yield
    finally:
        _ctx.reset(token)
        for env, value in saved.items():
            if value is None: os.environ.pop(env, None)
            else: os.environ[env] = value


def in_experiment():
    return bool(os.environ.get("ORBIT_TRIAL_ID") or os.environ.get("ORBIT_EXPERIMENT") == "1" or attribution().get("trial"))


# ---------------------------------------------------------------------------------------------------- provider data
def parse_duration(text):
    """'2m59.56s', '7.66s', '1h2m', '120ms', '30' -> seconds; None when it cannot be read."""
    if text is None: return None
    text = str(text).strip()
    try: return float(text)
    except ValueError: pass
    parts = re.findall(r"(\d+(?:\.\d+)?)(ms|h|m|s)", text)
    if not parts or "".join(n + u for n, u in parts) != text.replace(" ", ""): return None
    scale = {"h": 3600, "m": 60, "s": 1, "ms": 0.001}
    return sum(float(n) * scale[u] for n, u in parts)


def limits_from_headers(provider, headers):
    """Rate-limit windows the provider reported in its response headers."""
    if not headers: return []
    h = {k.lower(): v for k, v in dict(headers).items()}
    out, now = [], time.time()
    for name, limit in h.items():
        m = re.match(r"x-ratelimit-limit-(requests|tokens)(?:-(minute|hour|day))?$", name)
        if not m: continue
        unit, window = m.group(1), m.group(2) or HEADER_WINDOWS.get(provider, {}).get(m.group(1))
        suffix = name[len("x-ratelimit-limit-"):]
        try:
            lim = int(float(limit)); rem = h.get("x-ratelimit-remaining-" + suffix)
            rem = int(float(rem)) if rem is not None else None
        except ValueError:
            continue
        reset = parse_duration(h.get("x-ratelimit-reset-" + suffix))
        out.append({"unit": unit, "window": window or "unknown", "limit": lim, "remaining": rem,
                    "used": lim - rem if rem is not None else None, "reset_at": now + reset if reset is not None else None,
                    "source": "response headers"})
    return out


_429 = re.compile(r"(?i)on (tokens|requests) per (minute|hour|day)[^:]*:\s*Limit (\d+), Used (\d+), Requested (\d+)")


def classify_error(code, body="", headers=None):
    """Exact reason for a failed request, from the HTTP status and the provider's own message."""
    body = body or ""
    retry_in = parse_duration((dict(headers or {}).get("retry-after") or dict(headers or {}).get("Retry-After")))
    m_try = re.search(r"(?i)try again in (\d[0-9hms.]*?(?:ms|h|m|s))(?![0-9a-z])", body)
    if m_try: retry_in = parse_duration(m_try.group(1)) or retry_in
    info = {"http_code": code, "retry_in_s": retry_in, "limit": None}
    m = _429.search(body)
    if m:
        unit, window = m.group(1).lower(), m.group(2).lower()
        info["limit"] = {"unit": unit, "window": window, "limit": int(m.group(3)), "used": int(m.group(4)),
                         "remaining": max(0, int(m.group(3)) - int(m.group(4))), "requested": int(m.group(5)),
                         "reset_at": time.time() + retry_in if retry_in is not None else None, "source": "HTTP 429 reply"}
        kind = "daily quota exhausted" if window == "day" else f"rate limit (per {window})"
        info["reason"] = (f"{kind}: {unit} per {window} limit {m.group(3)}, used {m.group(4)}, this request needs {m.group(5)}")
    elif code == 429:
        kind = "rate limited"; info["reason"] = "HTTP 429 rate limited (the provider gave no limit details)"
    elif code in (500, 502, 503, 504, 408):
        kind = "temporary provider error"; info["reason"] = f"HTTP {code} temporary provider error"
    elif code in (401, 403):
        kind = "authentication error"; info["reason"] = f"HTTP {code}: key rejected or no access to this model"
    elif code is None:
        kind = "network error"; info["reason"] = monitor.redact(body)[:200] or "no response"
    else:
        kind = "request error"; info["reason"] = f"HTTP {code}: {monitor.redact(body)[:160]}"
    info["kind"] = kind
    m_org = re.search(r"(?i)organization `?([A-Za-z0-9_\-]+)`?", body)
    info["account"] = hashlib.sha256(m_org.group(1).encode()).hexdigest()[:8] if m_org else None   # never the raw id
    return info


# ---------------------------------------------------------------------------------------------------- recording
def _store_limits(con, provider, model, limits, key_id=None):
    for l in limits:
        con.execute("INSERT OR REPLACE INTO limits VALUES (?,?,?,?,?,?,?,?,?,?,?)",
                    (provider, model, l["unit"], l["window"], l["limit"], l.get("remaining"), l.get("used"),
                     l.get("reset_at"), l["source"], time.time(), key_id or ""))


def record(provider, model, prompt_tokens=None, completion_tokens=None, total_tokens=None, latency_s=None, headers=None,
           estimated=False, operation=None, key_id=None):
    """One successful request (key_id: the KeyRing id of the key used, e.g. groq#2). Returns the snapshot after it."""
    a = attribution()
    if total_tokens is None and (prompt_tokens is not None or completion_tokens is not None):
        total_tokens = (prompt_tokens or 0) + (completion_tokens or 0)
    limits = limits_from_headers(provider, headers)
    with _lock:
        try:
            with _conn() as con, con:
                con.execute("INSERT INTO requests(t, provider, model, prompt_tokens, completion_tokens, total_tokens, estimated,"
                            " latency_s, status, trial, task, operation, pid, key_id) VALUES (?,?,?,?,?,?,?,?,?,?,?,?,?,?)",
                            (time.time(), provider, model, prompt_tokens, completion_tokens, total_tokens, int(estimated),
                             latency_s, "ok", a.get("trial"), a.get("task"), operation or a.get("operation"), os.getpid(), key_id))
                _store_limits(con, provider, model, limits, key_id)
        except sqlite3.Error as exc:
            monitor.get("quota").warning("usage store not written: %s", exc)
    monitor.stats.count("llm_tokens", int(total_tokens or 0))
    snap = snapshot(provider, model, key_id)
    _check_thresholds(provider, model, snap)
    return snap


def record_error(provider, model, code, body="", headers=None, retrying=False, latency_s=None, operation=None, key_id=None):
    """A failed request: stores it with its exact reason and logs that reason with the recovery taken."""
    info = classify_error(code, body, headers)
    a = attribution()
    limits = limits_from_headers(provider, headers) + ([info["limit"]] if info["limit"] else [])
    with _lock:
        try:
            with _conn() as con, con:
                con.execute("INSERT INTO requests(t, provider, model, latency_s, status, http_code, reason, trial, task, operation, pid, key_id)"
                            " VALUES (?,?,?,?,?,?,?,?,?,?,?,?)", (time.time(), provider, model, latency_s, info["kind"], code,
                            info["reason"], a.get("trial"), a.get("task"), operation or a.get("operation"), os.getpid(), key_id))
                _store_limits(con, provider, model, limits, key_id)
        except sqlite3.Error as exc:
            monitor.get("quota").warning("usage store not written: %s", exc)
    monitor.stats.count("llm_errors")
    if info["kind"].startswith(("daily quota", "rate limit", "rate limited")):
        monitor.stats.count("quota_refusals")
    wait = f", provider says retry in {_fmt_s(info['retry_in_s'])}" if info["retry_in_s"] is not None else ""
    msg = f"{provider}/{model}{' key ' + key_id if key_id else ''}: {info['reason']}{wait}"
    (monitor.get("quota").warning if retrying else monitor.get("quota").error)(
        "%s | recovery: %s", msg, "retrying" if retrying else "none, request failed")
    if info["limit"]:
        _check_thresholds(provider, model, snapshot(provider, model, key_id))
    return info


def record_switch(from_provider, from_model, to_provider, to_model, reason):
    a, exp = attribution(), in_experiment()
    with _lock:
        with _conn() as con, con:
            con.execute("INSERT INTO switches(t, from_provider, from_model, to_provider, to_model, reason, trial, during_experiment)"
                        " VALUES (?,?,?,?,?,?,?,?)", (time.time(), from_provider, from_model, to_provider, to_model, reason,
                                                      a.get("trial"), int(exp)))
    monitor.stats.count("provider_switches")
    monitor.get("quota").warning("PROVIDER CHANGE %s/%s -> %s/%s (%s)%s", from_provider, from_model, to_provider, to_model,
                                 reason, " during an experiment trial: results after this point use a different model" if exp else "")


def record_key_switch(provider, model, from_key, to_key, reason):
    """Another API key of the same provider takes over (same model: results are comparable, but the change is recorded)."""
    a, exp = attribution(), in_experiment()
    with _lock:
        try:
            with _conn() as con, con:
                con.execute("INSERT INTO switches(t, from_provider, from_model, to_provider, to_model, reason, trial, during_experiment)"
                            " VALUES (?,?,?,?,?,?,?,?)", (time.time(), from_key, model, to_key, model, reason, a.get("trial"), int(exp)))
        except sqlite3.Error as exc:
            monitor.get("quota").warning("usage store not written: %s", exc)
    monitor.stats.count("key_switches")
    monitor.get("quota").warning("KEY CHANGE %s -> %s for %s/%s (%s)%s", from_key, to_key, provider, model, reason,
                                 " during an experiment trial (same model)" if exp else "")


# ---------------------------------------------------------------------------------------------------- reading
def _fmt_s(s):
    if s is None: return "?"
    s = max(0, int(round(s)))
    return f"{s // 3600}h{s % 3600 // 60:02d}m" if s >= 3600 else (f"{s // 60}m{s % 60:02d}s" if s >= 60 else f"{s}s")


def _fmt_n(n):
    return "?" if n is None else (f"{n / 1000:.1f}k" if abs(n) >= 10000 else str(n))


def configured_limits(provider, model):
    """ORBIT_QUOTA_LIMITS='groq:openai/gpt-oss-120b:tokens/day=200000;groq:*:requests/day=1000' (user-supplied)."""
    out = []
    for item in filter(None, (s.strip() for s in os.environ.get("ORBIT_QUOTA_LIMITS", "").split(";"))):
        m = re.match(r"^([^:]+):(.+):(tokens|requests)/(minute|hour|day|month)=(\d+)$", item)
        if m and m.group(1) == provider and m.group(2) in (model, "*"):
            out.append({"unit": m.group(3), "window": m.group(4), "limit": int(m.group(5))})
    return out


_WINDOW_S = {"minute": 60, "hour": 3600, "day": 86400, "month": 30 * 86400}


def local_usage(provider, model, seconds, con=None, key_id=None):
    own = con is None
    con = con or _db()
    q, args = ("SELECT COUNT(*), COALESCE(SUM(total_tokens),0), COALESCE(SUM(prompt_tokens),0), COALESCE(SUM(completion_tokens),0),"
               " SUM(estimated) FROM requests WHERE provider=? AND model=? AND status='ok' AND t>=?"), [provider, model, time.time() - seconds]
    if key_id: q += " AND key_id=?"; args.append(key_id)
    row = con.execute(q, args).fetchone()
    if own: con.close()
    return {"requests": row[0], "tokens": row[1], "prompt_tokens": row[2], "completion_tokens": row[3], "estimated_requests": row[4] or 0}


def snapshot(provider, model, key_id=None):
    """Quota windows (provider-reported or configured) and local counts for one provider/model (one key with key_id)."""
    provider, model, now = str(provider), str(model), time.time()
    try:
        con = _db()
    except (OSError, sqlite3.Error):
        return {"provider": provider, "model": model, "windows": [], "local": {}, "available": False}
    try:
        windows = []
        for unit, window, lim, rem, used, reset_at, source, t in con.execute(
                "SELECT unit, window, lim, remaining, used, reset_at, source, t FROM limits WHERE provider=? AND model=? AND key_id=?",
                (provider, model, key_id or "")):
            if (reset_at is not None and reset_at < now) or (reset_at is None and now - t > _WINDOW_S.get(window, 86400)):
                continue                                     # past its reset (or older than its window): the numbers are stale
            pct = round(100.0 * (lim - rem) / lim, 1) if lim and rem is not None else None
            windows.append({"unit": unit, "window": window, "limit": lim, "remaining": rem, "used": used, "pct": pct,
                            "reset_at": reset_at, "source": source, "age_s": round(now - t)})
        reported = {(w["unit"], w["window"]) for w in windows}
        for c in configured_limits(provider, model):
            if (c["unit"], c["window"]) in reported or c["window"] not in _WINDOW_S: continue
            u = local_usage(provider, model, _WINDOW_S[c["window"]], con)
            used = u["tokens"] if c["unit"] == "tokens" else u["requests"]
            windows.append({"unit": c["unit"], "window": c["window"], "limit": c["limit"], "remaining": max(0, c["limit"] - used),
                            "used": used, "pct": round(100.0 * used / c["limit"], 1), "reset_at": None,
                            "source": "configured limit, local count (other clients of the same key are not seen)"})
        local = {"last_24h": local_usage(provider, model, 86400, con, key_id), "last_30d": local_usage(provider, model, 30 * 86400, con, key_id)}
    finally:
        con.close()
    return {"provider": provider, "model": model, "key_id": key_id, "windows": windows, "local": local, "available": bool(windows)}


def estimate(provider, model, snap=None):
    """ESTIMATE of how many more tasks fit in the tightest token window, from this provider/model's past tasks."""
    snap = snap or snapshot(provider, model)
    tok = [w for w in snap["windows"] if w["unit"] == "tokens" and w["remaining"] is not None]
    try:
        con = _db()
        try:
            rows = con.execute("SELECT COALESCE(task, trial), SUM(total_tokens), MAX(t) - MIN(t) FROM requests WHERE provider=? AND model=?"
                               " AND status='ok' AND COALESCE(task, trial) IS NOT NULL GROUP BY COALESCE(task, trial)"
                               " ORDER BY MAX(t) DESC LIMIT 50", (str(provider), str(model))).fetchall()
        finally:
            con.close()
    except sqlite3.Error:
        rows = []
    if not tok or not rows:
        return None
    per_task = sum(r[1] or 0 for r in rows) / len(rows)
    if per_task <= 0: return None
    tight = min(tok, key=lambda w: w["remaining"])
    n = int(tight["remaining"] // per_task)
    durations = [r[2] for r in rows if r[2]]
    return {"tasks": n, "tokens_per_task": round(per_task), "window": tight["window"], "based_on_tasks": len(rows),
            "time_s": round(n * sum(durations) / len(durations)) if durations else None}


def key_ids(provider, model):
    """Key ids with stored limits or requests for this provider/model ('' = recorded without a key id)."""
    try:
        with _conn() as con:
            rows = con.execute("SELECT DISTINCT COALESCE(key_id,'') FROM limits WHERE provider=? AND model=? UNION "
                               "SELECT DISTINCT COALESCE(key_id,'') FROM requests WHERE provider=? AND model=?",
                               (str(provider), str(model), str(provider), str(model))).fetchall()
        return sorted(r[0] for r in rows)
    except sqlite3.Error:
        return []


def status_lines(provider, model, key_id=None, keys=None):
    """Quota lines for provider/model; with several keys one block per key. `keys`: only these key ids (the keys
    configured now), so keys recorded earlier but no longer configured are not listed."""
    provider, model = str(provider), str(model)
    if key_id is None:
        keyed = [k for k in key_ids(provider, model) if k]
        if keys is not None:
            keyed = [k for k in keys if k]
        if keyed:                                        # several keys: each has its own provider-reported windows
            out = []
            for k in keyed: out += status_lines(provider, model, k)
            return out
    try: snap = snapshot(provider, model, key_id)
    except (sqlite3.Error, TypeError, ValueError) as e:              # a display problem must never stop a chat or a run
        return [f"{provider}/{model}", f"  {UNAVAILABLE} (usage store unreadable: {type(e).__name__})"]
    out = [f"{provider}/{model}" + (f" key {key_id}" if key_id else "")]
    if not snap["available"]:
        out.append(f"  {UNAVAILABLE} (no limits reported yet by the provider)")
    for w in sorted(snap["windows"], key=lambda w: (w["unit"], _WINDOW_S.get(w["window"], 0))):
        reset = f", resets in {_fmt_s(w['reset_at'] - time.time())}" if w["reset_at"] else ", reset time not reported"
        pct = f" ({w['pct']:.0f}% used)" if w["pct"] is not None else ""
        out.append(f"  {w['unit']}/{w['window']}: {_fmt_n(w['remaining'])} of {_fmt_n(w['limit'])} left{pct}{reset} [{w['source']}]")
    d = snap["local"].get("last_24h", {})
    if d:
        est = f", {d['estimated_requests']} of them estimated" if d.get("estimated_requests") else ""
        out.append(f"  this machine, last 24 h: {d['requests']} requests, {d['tokens']} tokens "
                   f"(in {d['prompt_tokens']} / out {d['completion_tokens']}){est}")
    e = estimate(provider, model, snap)
    if e:
        t = f", about {_fmt_s(e['time_s'])}" if e["time_s"] else ""
        out.append(f"  ESTIMATE: about {e['tasks']} more tasks in the {e['window']} window{t} "
                   f"(average {e['tokens_per_task']} tokens over the last {e['based_on_tasks']} tasks)")
    return out


def short_status(provider, model, snap=None):
    """One compact clause for the per-request log line."""
    snap = snap or snapshot(provider, model)
    if not snap["available"]:
        return UNAVAILABLE
    parts = []
    for w in sorted(snap["windows"], key=lambda w: (w["unit"], _WINDOW_S.get(w["window"], 0))):
        parts.append(f"{w['unit'][:3]}/{w['window']} {_fmt_n(w['remaining'])}/{_fmt_n(w['limit'])} left")
    return ", ".join(parts)


def thresholds():
    try:
        return sorted(float(x) for x in os.environ.get("ORBIT_QUOTA_WARN", "70,85,95").split(",") if x.strip())
    except ValueError:
        return [70.0, 85.0, 95.0]


def _check_thresholds(provider, model, snap):
    levels = thresholds()
    for w in snap["windows"]:
        if w["pct"] is None or w["window"] == "minute":      # per-minute windows refill by themselves; retries handle them
            continue
        crossed = [lv for lv in levels if w["pct"] >= lv]
        if not crossed: continue
        level = crossed[-1]
        kid = snap.get("key_id")
        key = (provider, model, kid, w["unit"], w["window"], level)
        if key in _warned: continue
        _warned.add(key)
        others = [k for k in configured_key_ids(provider) if k != kid] if kid else []
        alt = alternatives(provider, model)
        hint = (f"; other configured keys: {', '.join(others)} (used automatically if this key is refused)" if others else "") +                (f"; configured alternative: {alt[0][0]}/{alt[0][1]}" if alt else
                ("" if others else "; no other key and no alternative provider configured (ORBIT_LLM_FALLBACKS)"))
        log = monitor.get("quota")
        (log.error if level >= levels[-1] and not others and not alt else log.warning)(
            "QUOTA %s/%s%s %s per %s at %.0f%% (>= %.0f%%): %s of %s left%s%s", provider, model, f" key {kid}" if kid else "", w["unit"], w["window"],
            w["pct"], level, _fmt_n(w["remaining"]), _fmt_n(w["limit"]),
            f", resets in {_fmt_s(w['reset_at'] - time.time())}" if w["reset_at"] else "", hint)


# ---------------------------------------------------------------------------------------------------- alternatives
def configured_key_ids(provider):
    """Ids (groq#1, groq#3 ...) of the API keys set now for an OpenAI-compatible provider; values are never returned."""
    try:
        from orbit_ros.llm import KEY_VARS
        from orbit_ros.keyring import key_vars
        base = KEY_VARS.get(provider)
        if not base: return []
        return [f"{provider}#{n}" for n, v in enumerate(key_vars(base), 1) if os.environ.get(v, "").strip()]
    except Exception:
        return []


def alternatives(provider=None, model=None):
    """Configured fallbacks (ORBIT_LLM_FALLBACKS='cerebras:gpt-oss-120b,openrouter:x/y') whose API key is set."""
    from orbit_ros.llm import KEY_VARS
    out = []
    for item in filter(None, (s.strip() for s in os.environ.get("ORBIT_LLM_FALLBACKS", "").split(","))):
        p, _, m = item.partition(":")
        if p in KEY_VARS and m and os.environ.get(KEY_VARS[p]) and (p, m) != (provider, model):
            out.append((p, m))
    return out


def switch_policy():
    """off (default): only warn and suggest. ask: the chat asks before switching. auto: switch outside experiments."""
    policy = os.environ.get("ORBIT_PROVIDER_SWITCH", "off").strip().lower()
    policy = policy if policy in ("off", "ask", "auto") else "off"
    return "off" if policy == "auto" and in_experiment() else policy


# ---------------------------------------------------------------------------------------------------- report
def report_lines():
    try:
        con = _db()
    except (OSError, sqlite3.Error) as exc:
        return [f"usage store unavailable: {exc}"]
    try:
        lines = [f"usage store: {DB_PATH}"]
        pairs = con.execute("SELECT DISTINCT provider, model FROM requests UNION SELECT DISTINCT provider, model FROM limits").fetchall()
        for p, m in pairs:
            lines += status_lines(p, m)
            errs = con.execute("SELECT status, COUNT(*), MAX(t) FROM requests WHERE provider=? AND model=? AND status!='ok' AND t>=?"
                               " GROUP BY status", (p, m, time.time() - 86400)).fetchall()
            for st, n, t in errs:
                lines.append(f"  last 24 h: {n} x {st} (latest {time.strftime('%H:%M:%S', time.localtime(t))})")
        for label, col in (("trial", "trial"), ("task", "task"), ("operation", "operation")):
            rows = con.execute(f"SELECT {col}, provider, model, COUNT(*), COALESCE(SUM(prompt_tokens),0), COALESCE(SUM(completion_tokens),0),"
                               f" COALESCE(SUM(total_tokens),0), SUM(status!='ok') FROM requests WHERE {col} IS NOT NULL"
                               f" GROUP BY {col}, provider, model ORDER BY MAX(t) DESC LIMIT 15").fetchall()
            if rows:
                lines.append(f"per {label} (latest 15):")
                for r in rows:
                    lines.append(f"  {r[0]}: {r[1]}/{r[2]} {r[3]} requests, {r[6]} tokens (in {r[4]} / out {r[5]}), {r[7]} refused or failed")
        sw = con.execute("SELECT t, from_provider, from_model, to_provider, to_model, reason, trial, during_experiment FROM switches"
                         " ORDER BY t DESC LIMIT 10").fetchall()
        if sw:
            lines.append("provider/model changes:")
            for t, fp, fm, tp, tm, reason, trial, exp in sw:
                lines.append(f"  {time.strftime('%Y-%m-%d %H:%M:%S', time.localtime(t))} {fp}/{fm} -> {tp}/{tm} ({reason})"
                             + (f" during trial {trial}" if exp else ""))
    finally:
        con.close()
    if not pairs:
        lines.append("no LLM requests recorded yet")
    return lines


def main(argv=None):
    for line in report_lines():
        print(line)
    return 0


if __name__ == "__main__":
    sys.exit(main())
