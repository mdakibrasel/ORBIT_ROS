"""Several API keys for one provider, with failover.

Keys come from the environment / .env: GROQ_API_KEY, GROQ_API_KEY_2 ... GROQ_API_KEY_9 (likewise for the other
OpenAI-compatible providers). A key is only ever shown by its id ("groq#2") and a short hash, never by its value.

When a request fails, `report()` decides what to do from the classified error (orbit_ros.quota.classify_error):
  - key rejected (401/403): that key is not used again in this process;
  - daily quota exhausted: the key waits until the reset the provider gave (one hour if none). Providers count the daily
    quota per account (Groq: per organization), so every key seen in the same account waits too;
  - per-minute rate limit: the key waits for the provider's retry time (20 s if none);
  - temporary error / network error: the same key is retried; after two in a row it rests for 60 s.
Then the next available key is used at once. Only when every key is resting does the caller wait (if the earliest
key is back within `max_wait_s`), and otherwise it fails with the reason and the earliest reset time.
Every change of key is logged and stored with the provider/model changes (orbit_ros.quota.record_key_switch).
"""
import hashlib, os, threading, time

MAX_KEYS = 9


def key_vars(base_var):
    return [base_var] + [f"{base_var}_{n}" for n in range(2, MAX_KEYS + 1)]


def fingerprint(key):
    return hashlib.sha256(key.encode()).hexdigest()[:8]


class AllKeysBlocked(RuntimeError):
    def __init__(self, provider, reasons, wait_s):
        self.wait_s = wait_s
        where = f"; the first key is available again in {_fmt(wait_s)}" if wait_s is not None else ""
        super().__init__(f"all {len(reasons)} {provider} API key(s) unavailable: " + "; ".join(reasons) + where)


def _fmt(s):
    if s is None: return "unknown time"
    s = int(max(0, s))
    return f"{s // 3600} h {s % 3600 // 60} min" if s >= 3600 else (f"{s // 60} min {s % 60} s" if s >= 60 else f"{s} s")


class KeyRing:
    def __init__(self, provider, base_var, environ=None, keys=None, max_wait_s=65.0, model=None, ids=None):
        """Keys from the environment get stable ids from their variable (GROQ_API_KEY -> groq#1, GROQ_API_KEY_3 -> groq#3),
        so usage stays attributed to the same key whichever keys are set; explicit `keys` get `ids` or groq#1, #2 ..."""
        env = os.environ if environ is None else environ
        if keys is None:
            values = [env.get(v, "").strip() for v in key_vars(base_var)]
            ids = [f"{provider}#{n}" for n in range(1, len(values) + 1)]
        else:
            values = list(keys)
            ids = list(ids) if ids is not None else [None] * len(values)
        self.provider, self.model, self.max_wait_s = provider, model, max_wait_s
        self.slots, seen = [], set()
        for value, sid in zip(values, ids):
            if not value or value in seen: continue
            seen.add(value)
            self.slots.append({"id": sid or f"{provider}#{len(self.slots) + 1}", "key": value, "fp": fingerprint(value),
                               "until": 0.0, "reason": None, "account": None, "fails": 0, "dead": False})
        self.i = 0
        self._lock = threading.Lock()

    def __len__(self): return len(self.slots)

    def label(self, slot): return f"{slot['id']} (key {slot['fp']})"

    def _usable(self, s, now): return not s["dead"] and s["until"] <= now

    def current(self):
        """The key to use now; raises AllKeysBlocked when none is usable."""
        with self._lock:
            now = time.time()
            for k in range(len(self.slots)):
                s = self.slots[(self.i + k) % len(self.slots)]
                if self._usable(s, now):
                    self.i = (self.i + k) % len(self.slots)
                    return s
            waits = [s["until"] - now for s in self.slots if not s["dead"]]
            raise AllKeysBlocked(self.provider, [f"{s['id']}: {s['reason'] or 'unavailable'}" for s in self.slots],
                                 min(waits) if waits else None)

    def ok(self, slot):
        slot["fails"] = 0

    def report(self, slot, info):
        """Record a failed request on `slot` (info from quota.classify_error). Returns
        {"action": "switch", "to": slot} | {"action": "retry"} | {"action": "wait", "wait_s": s} | {"action": "fail", "error": e}."""
        kind, now = info.get("kind", ""), time.time()
        retry_in = info.get("retry_in_s")
        account = info.get("account")
        with self._lock:
            if account: slot["account"] = account
            if kind == "authentication error":
                slot["dead"], slot["reason"] = True, info.get("reason") or "key rejected"
            elif kind == "daily quota exhausted":
                lim = info.get("limit") or {}
                until = lim.get("reset_at") or (now + (retry_in if retry_in is not None else 3600.0))
                slot["until"], slot["reason"] = until, info.get("reason") or kind
                if slot["account"]:                      # account-level quota: every key of that account is out too
                    for s in self.slots:
                        if s is not slot and s["account"] == slot["account"]:
                            s["until"] = max(s["until"], until); s["reason"] = f"same account as {slot['id']}: {kind}"
            elif kind.startswith("rate limit") or kind == "rate limited":
                slot["until"], slot["reason"] = now + (retry_in if retry_in is not None else 20.0), info.get("reason") or kind
            elif kind in ("temporary provider error", "network error"):
                slot["fails"] += 1
                if slot["fails"] < 2 or len(self.slots) == 1:
                    return {"action": "retry"}
                slot["until"], slot["reason"], slot["fails"] = now + 60.0, info.get("reason") or kind, 0
            else:
                return {"action": "fail", "error": info.get("reason") or kind}
        try:
            nxt = self.current()
        except AllKeysBlocked as e:
            if e.wait_s is not None and e.wait_s <= self.max_wait_s:
                return {"action": "wait", "wait_s": max(0.5, e.wait_s)}
            return {"action": "fail", "error": str(e)}
        if nxt is slot:
            return {"action": "retry"}
        self._announce(slot, nxt, info)
        return {"action": "switch", "to": nxt}

    def _announce(self, old, new, info):
        reason = f"key failover: {info.get('reason') or info.get('kind')}"
        try:
            from orbit_ros import quota
            quota.record_key_switch(self.provider, self.model, old["id"], new["id"], reason)
        except Exception:
            pass

    def status(self):
        now = time.time()
        out = []
        for s in self.slots:
            state = "rejected" if s["dead"] else ("ready" if s["until"] <= now else f"resting {_fmt(s['until'] - now)}")
            out.append({"id": s["id"], "key": s["fp"], "state": state, "reason": s["reason"],
                        "account": s["account"]})
        return out
