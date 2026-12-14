"""Terminal monitoring and persistent run logs for ORBIT ROS processes.

setup(component) installs, once per process, a console handler on stderr (stdout stays free for the MCP protocol and
for chat output) and a rotating file under logs/. Secrets are redacted from both. The module also keeps run counters,
operation timings and resource samples, and prints a summary when the process ends.
"""
import atexit, logging, logging.handlers, os, re, sys, threading, time, traceback
from contextlib import contextmanager

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LOG_DIR = os.environ.get("ORBIT_LOG_DIR") or os.path.join(ROOT, "logs")
LOGGER = "orbit"
_lock = threading.RLock()
_state = {"component": None, "file": None, "started": None}
logging.getLogger(LOGGER).addHandler(logging.NullHandler())   # silent until setup() in library use

_SECRET_PATTERNS = [
    re.compile(r"\b(gsk_|sk-|sk_live_|sk_test_|csk-|xai-|ghp_|gho_|github_pat_|hf_)[A-Za-z0-9_\-]{8,}"),
    re.compile(r"\bAIza[0-9A-Za-z_\-]{20,}"),
    re.compile(r"(?i)((?:api[_-]?key|token|secret|password|passwd|authorization)[\"']?\s*[:=]\s*[\"']?(?:bearer\s+|basic\s+)?)[^\s\"',;\[]{4,}"),
    re.compile(r"(?i)(bearer\s+)[A-Za-z0-9._\-]{8,}"),
]
_SECRET_ENV = re.compile(r"(?i)(KEY|TOKEN|SECRET|PASSWORD|PASSWD|CREDENTIAL)")


def redact(text):
    text = str(text)
    for name, value in os.environ.items():
        if value and len(value) >= 8 and _SECRET_ENV.search(name) and value in text:
            text = text.replace(value, "[REDACTED]")
    for pat in _SECRET_PATTERNS:
        text = pat.sub(lambda m: (m.group(1) if m.lastindex else "") + "[REDACTED]", text)
    return text


class _RedactFilter(logging.Filter):
    def filter(self, record):
        record.msg = redact(record.getMessage()); record.args = ()
        if record.exc_info and not record.exc_text:
            record.exc_text = redact("".join(traceback.format_exception(*record.exc_info)))
            record.exc_info = None
        elif record.exc_text:
            record.exc_text = redact(record.exc_text)
        return True


_COLORS = {"DEBUG": "\033[90m", "INFO": "\033[36m", "WARNING": "\033[33m", "ERROR": "\033[31m", "CRITICAL": "\033[41m"}
_LEVEL = {"WARNING": "WARN", "CRITICAL": "CRIT"}


class _ConsoleFormatter(logging.Formatter):
    def __init__(self, color):
        super().__init__(); self.color = color

    def format(self, record):
        ts = time.strftime("%H:%M:%S", time.localtime(record.created)) + f".{int(record.msecs):03d}"
        lvl = _LEVEL.get(record.levelname, record.levelname)
        area = getattr(record, "area", record.name.split(".", 1)[-1] if "." in record.name else "")
        line = f"{ts} {lvl:<5} {area:<8} {record.getMessage()}"
        if self.color:
            line = f"{_COLORS.get(record.levelname, '')}{ts} {lvl:<5}\033[0m {area:<8} {record.getMessage()}"
        if record.exc_text and (os.environ.get("ORBIT_DEBUG") == "1" or record.levelno >= logging.CRITICAL):
            line += "\n" + record.exc_text
        return line


class _FileFormatter(logging.Formatter):
    def format(self, record):
        ts = time.strftime("%Y-%m-%dT%H:%M:%S", time.gmtime(record.created)) + f".{int(record.msecs):03d}Z"
        area = getattr(record, "area", record.name)
        out = f"{ts} {record.levelname:<8} pid={record.process} {area}: {record.getMessage()}"
        if record.exc_text:
            out += "\n" + record.exc_text
        return out


class _Counter(logging.Handler):
    def emit(self, record):
        if record.levelno >= logging.ERROR: stats.count("errors")
        elif record.levelno >= logging.WARNING: stats.count("warnings")


class Stats:
    def __init__(self):
        self.t0 = time.monotonic(); self.counts = {}; self.timings = {}; self._lk = threading.Lock()

    def count(self, key, n=1):
        with self._lk: self.counts[key] = self.counts.get(key, 0) + n

    def timing(self, key, seconds):
        with self._lk: self.timings.setdefault(key, []).append(seconds)


stats = Stats()


def _retention(directory, keep_days, keep_files):
    try:
        files = sorted((os.path.join(directory, f) for f in os.listdir(directory) if f.endswith(".log") or ".log." in f),
                       key=os.path.getmtime, reverse=True)
    except OSError:
        return
    cutoff = time.time() - keep_days * 86400
    for i, path in enumerate(files):
        if i >= keep_files or os.path.getmtime(path) < cutoff:
            try: os.remove(path)
            except OSError: pass


class _ConsoleHandler(logging.StreamHandler):
    """Skips a stream that is already closed (the end-of-session summary runs at exit, possibly after the stream)."""
    def emit(self, record):
        if getattr(self.stream, "closed", False): return
        super().emit(record)


def setup(component, console_level=None, file_level=logging.DEBUG, summary=True, stream=None):
    """Configure the 'orbit' logger for this process once; returns it."""
    log = logging.getLogger(LOGGER)
    with _lock:
        if _state["component"]:
            return log
        _state.update(component=component, started=time.time())
        log.setLevel(logging.DEBUG); log.propagate = False
        level = console_level or os.environ.get("ORBIT_LOG_LEVEL", "INFO").upper()
        stream = stream or sys.stderr
        console = _ConsoleHandler(stream)
        color = hasattr(stream, "isatty") and stream.isatty() and not os.environ.get("NO_COLOR")
        if color and os.name == "nt":
            os.system("")                                   # enables ANSI sequences in the Windows console
        console.setFormatter(_ConsoleFormatter(color)); console.setLevel(level)
        console.addFilter(_RedactFilter())
        log.addHandler(console)
        if os.environ.get("ORBIT_LOG_FILE", "1") != "0":
            try:
                os.makedirs(LOG_DIR, exist_ok=True)
                _retention(LOG_DIR, int(os.environ.get("ORBIT_LOG_RETENTION_DAYS", "14")), int(os.environ.get("ORBIT_LOG_KEEP", "60")))
                path = os.path.join(LOG_DIR, f"{component}_{time.strftime('%Y%m%dT%H%M%SZ', time.gmtime())}_{os.getpid()}.log")
                fh = logging.handlers.RotatingFileHandler(path, maxBytes=5_000_000, backupCount=3, encoding="utf-8", delay=True)
                fh.setFormatter(_FileFormatter()); fh.setLevel(file_level); fh.addFilter(_RedactFilter())
                log.addHandler(fh); _state["file"] = path
            except OSError as exc:
                log.warning("log file disabled: %s", exc)
        log.addHandler(_Counter())
        if summary:
            atexit.register(print_summary)
    return log


def get(area):
    return logging.LoggerAdapter(logging.getLogger(LOGGER), {"area": area})


def log_file():
    return _state["file"]


@contextmanager
def timed(area, operation, key=None, level=logging.DEBUG):
    """Time an operation; logs and records its duration, also when it raises."""
    t0 = time.perf_counter()
    try:
        yield
    finally:
        dt = time.perf_counter() - t0
        stats.timing(key or operation, dt)
        get(area).log(level, "%s took %.2f s", operation, dt)


def error(area, message, exc=None, cause=None, recovery=None):
    """An error with its module, a root cause when known, and the recovery taken; traceback goes to the log file."""
    parts = [message]
    if cause: parts.append(f"cause: {cause}")
    if recovery: parts.append(f"recovery: {recovery}")
    get(area).error(" | ".join(parts), exc_info=exc if exc is not None else False)


def recovery(area, what, ok):
    stats.count("recoveries"); stats.count("recoveries_ok" if ok else "recoveries_failed")
    (get(area).info if ok else get(area).warning)("recovery %s: %s", "succeeded" if ok else "failed", what)


_last_progress = {}


def progress(area, key, message, every_s=2.0):
    """Progress line rate-limited per key so long tasks do not flood the terminal (all of them go to the file)."""
    now = time.monotonic()
    log = get(area)
    if now - _last_progress.get(key, 0.0) >= every_s:
        _last_progress[key] = now; log.info(message)
    else:
        log.debug(message)


def resources():
    try:
        import psutil
        p = psutil.Process()
        with p.oneshot():
            return {"cpu_s": round(sum(p.cpu_times()[:2]), 1), "rss_mb": round(p.memory_info().rss / 1e6, 1),
                    "threads": p.num_threads(), "system_cpu_pct": psutil.cpu_percent(interval=None),
                    "system_mem_pct": psutil.virtual_memory().percent}
    except Exception:
        return {}


def _pct(values, q):
    v = sorted(values); return v[min(len(v) - 1, int(round(q * (len(v) - 1))))]


def summary_lines():
    elapsed = time.monotonic() - stats.t0
    c = dict(stats.counts)
    lines = [f"run summary ({_state['component']}): {elapsed:.1f} s total"]
    keys = ("tasks_ok", "tasks_failed", "tasks_rejected", "tool_calls", "tool_errors", "llm_calls", "retries", "recoveries",
            "recoveries_ok", "recoveries_failed", "llm_tokens", "llm_errors", "quota_refusals", "provider_switches", "key_switches", "warnings", "errors")
    lines.append("  " + ", ".join(f"{k}={c.get(k, 0)}" for k in keys))
    for k, vals in sorted(stats.timings.items()):
        if vals:
            lines.append(f"  {k}: n={len(vals)} median={_pct(vals, 0.5):.2f}s max={max(vals):.2f}s total={sum(vals):.1f}s")
    r = resources()
    if r:
        lines.append("  resources: " + ", ".join(f"{k}={v}" for k, v in r.items()))
    if _state["file"]:
        lines.append(f"  log file: {_state['file']}")
    return lines


def print_summary():
    log = get("summary")
    for line in summary_lines():
        log.info(line)
    for h in logging.getLogger(LOGGER).handlers:
        try: h.flush()
        except Exception: pass
