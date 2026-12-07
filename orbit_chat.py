r"""ORBIT chat: test the MCP server in natural language with YOUR API key, without Claude Desktop or VS Code (ORBIT ROS v1.00).

It starts orbit_mcp_server.py exactly as an AI client does (MCP over stdio), gives the server's tools to a language model, and runs
every tool call the model asks for through the real MCP server. Keys come from .env (copy .env.example to .env and paste one key).

    .venv\Scripts\python.exe orbit_chat.py --provider gemini                     # NAO in live Webots via the bridge
    .venv\Scripts\python.exe orbit_chat.py --provider groq --once "go to the kitchen and stand in front of the fridge"
    .venv\Scripts\python.exe orbit_chat.py --provider groq --once "/preview go to the kitchen"
    .\START_STOP_ORBIT.ps1 -Mode server                                               # open the house first

Providers: gemini, groq, cerebras, openrouter, openai (all through their OpenAI-compatible chat endpoint, standard library only).
Model: --model, else <PROVIDER>_MODEL from .env. Type "quit" to leave. Keys are never printed or logged.
"""
from __future__ import annotations
import argparse, json, os, sys, time, urllib.error, urllib.request
ROOT = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, ROOT)
from orbit_ros import monitor, quota
from orbit_ros.keyring import AllKeysBlocked, KeyRing
from orbit_ros.env_config import load_env
from orbit_ros.llm import BASE_URLS, KEY_VARS
from orbit_ros.nao.room_requests import RoomDialog, needs_room, selected_room

BASE_URLS = dict(BASE_URLS, gemini="https://generativelanguage.googleapis.com/v1beta/openai")
KEY_VARS = dict(KEY_VARS, gemini="GEMINI_API_KEY")
DEFAULT_SERVER_ARGS = ["--robot", "nao", "--sim", "webots"]

class McpConnection:
    """The MCP client side: initialize, tools/list, tools/call against orbit_mcp_server.py over stdio."""
    def __init__(self, server_args):
        from orbit_mcp_server import _Client
        self.c = _Client([sys.executable, os.path.join(ROOT, "orbit_mcp_server.py")] + list(server_args))
        init = self.c.request("initialize", {"protocolVersion": "2025-06-18", "capabilities": {},
                                             "clientInfo": {"name": "orbit-chat", "version": "1"}})["result"]
        self.server_info, self.instructions = init["serverInfo"], init.get("instructions", "")
        self.c.notify("notifications/initialized")
        self.tools = self.c.request("tools/list")["result"]["tools"]
    def call(self, name, arguments):
        t0 = time.perf_counter()
        r = self.c.request("tools/call", {"name": name, "arguments": arguments})
        dt = time.perf_counter() - t0
        monitor.stats.count("tool_calls"); monitor.stats.timing("tool_call", dt)
        log = monitor.get("mcp")
        if "error" in r:
            log.error("tool %s -> protocol error %s (%.2f s)", name, r["error"].get("message", ""), dt)
            return json.dumps({"status": "error", "message": r["error"].get("message", "")})
        text = "\n".join(c.get("text", "") for c in r["result"]["content"])
        try: status = json.loads(text).get("status", "ok")
        except (ValueError, AttributeError): status = "ok"
        if r["result"].get("isError"):
            monitor.stats.count("tool_errors"); log.warning("tool %s -> %s (%.2f s)", name, status, dt)
        else:
            log.debug("tool %s -> %s (%.2f s)", name, status, dt)
        return text
    def close(self): self.c.close()

class ChatModel:
    """OpenAI-compatible chat completions with tool calling."""
    def __init__(self, provider, model, base_url=None, api_key=None, timeout=120, max_retries=4):
        if provider not in BASE_URLS: raise ValueError(f"unknown provider {provider}; choose from {sorted(BASE_URLS)}")
        self.model = model or os.getenv(provider.upper() + "_MODEL", "")
        self.keys = KeyRing(provider, KEY_VARS[provider], keys=[api_key] if api_key else None, model=self.model)
        if not len(self.keys): raise RuntimeError(f"Set {KEY_VARS[provider]} in .env (copy .env.example to .env first)")
        self._slot = self.keys.current()
        if not self.model: raise RuntimeError(f"Set {provider.upper()}_MODEL in .env or pass --model")
        self.provider, self.timeout, self.max_retries = provider, timeout, max_retries
        self.url = (base_url or os.getenv(provider.upper() + "_BASE_URL") or BASE_URLS[provider]).rstrip("/") + "/chat/completions"
        self.reset_usage()

    def switch(self, provider, model, reason):
        """Change provider/model; every change is recorded and shown (it changes what later results mean)."""
        if provider not in BASE_URLS: raise ValueError(f"unknown provider {provider}")
        keys = KeyRing(provider, KEY_VARS[provider], model=model)
        if not len(keys): raise RuntimeError(f"{KEY_VARS[provider]} is not set")
        quota.record_switch(self.provider, self.model, provider, model, reason)
        self.provider, self.model, self.keys = provider, model, keys
        self._slot = keys.current()
        self.url = (os.getenv(provider.upper() + "_BASE_URL") or BASE_URLS[provider]).rstrip("/") + "/chat/completions"

    @property
    def key(self): return self._slot["key"]

    @property
    def key_id(self): return self._slot["id"]

    def reset_usage(self):
        """Measured, never estimated: the provider's own `usage` counts, request latency, and the time spent waiting on
        rate limits (kept apart, so a free-tier per-minute limit is not reported as model latency)."""
        self.usage = {"calls": 0, "prompt_tokens": 0, "completion_tokens": 0, "total_tokens": 0, "latency_s": 0.0,
                      "rate_limit_wait_s": 0.0, "retries": 0, "request_bytes": 0}

    def ask(self, messages, tools):
        body = json.dumps({"model": self.model, "messages": messages, "tools": tools, "temperature": 0}).encode()
        attempt, tries = 0, 0
        while True:
            tries += 1
            try: self._slot = self.keys.current()
            except AllKeysBlocked as e: raise RuntimeError(str(e)) from None
            req = urllib.request.Request(self.url, data=body, method="POST", headers={"Authorization": "Bearer " + self.key,
                                         "Content-Type": "application/json", "User-Agent": "orbit-chat/0.16"})
            try:
                t0 = time.perf_counter()
                with urllib.request.urlopen(req, timeout=self.timeout) as r:
                    reply = json.loads(r.read().decode()); headers = dict(r.headers)
                u, used = self.usage, reply.get("usage") or {}
                dt = time.perf_counter() - t0
                u["calls"] += 1; u["latency_s"] += dt; u["request_bytes"] += len(body)
                for k in ("prompt_tokens", "completion_tokens", "total_tokens"):
                    u[k] += int(used.get(k) or 0)
                monitor.stats.count("llm_calls"); monitor.stats.timing("llm_call", dt)
                estimated = not used
                if estimated:                                   # provider sent no usage: rough local estimate, marked as such
                    used = {"prompt_tokens": len(body) // 4, "completion_tokens": len(json.dumps(reply)) // 4}
                self.keys.ok(self._slot)
                snap = quota.record(self.provider, self.model, used.get("prompt_tokens"), used.get("completion_tokens"),
                                    used.get("total_tokens"), dt, headers, estimated=estimated, operation="chat",
                                    key_id=self.key_id if len(self.keys) > 1 else None)
                monitor.get("llm").info("%s/%s%s %.2f s, tokens in %s out %s%s | %s", self.provider, self.model,
                                        f" [{self.key_id}]" if len(self.keys) > 1 else "", dt,
                                        used.get("prompt_tokens", "?"), used.get("completion_tokens", "?"),
                                        " (estimated)" if estimated else "", quota.short_status(self.provider, self.model, snap))
                return reply["choices"][0]["message"]
            except urllib.error.HTTPError as e:
                detail = e.read().decode(errors="replace")[:600]
                kid = self.key_id if len(self.keys) > 1 else None
                if e.code in (401, 403, 429, 500, 502, 503, 504) and len(self.keys) > 1 and tries <= self.max_retries + len(self.keys):
                    info = quota.classify_error(e.code, detail, dict(e.headers or {}))
                    decision = self.keys.report(self._slot, info)
                    quota.record_error(self.provider, self.model, e.code, detail, dict(e.headers or {}),
                                       retrying=decision["action"] != "fail", operation="chat", key_id=kid)
                    if decision["action"] == "switch": continue          # next key at once: no waiting, no retry used
                    if decision["action"] == "wait":
                        self.usage["rate_limit_wait_s"] += decision["wait_s"]; time.sleep(decision["wait_s"]); continue
                    if decision["action"] == "fail": raise RuntimeError(f"{self.provider} HTTP {e.code}: {decision['error']}") from None
                retryable = (e.code in (429, 500, 502, 503, 504) or (e.code == 400 and "tool_use_failed" in detail)) and attempt < self.max_retries
                if (e.code != 400 or not retryable) and not (e.code in (401, 403, 429, 500, 502, 503, 504) and len(self.keys) > 1):
                    quota.record_error(self.provider, self.model, e.code, detail, dict(e.headers or {}), retrying=retryable, operation="chat", key_id=kid)
                if e.code in (429, 500, 502, 503, 504) and attempt < self.max_retries:
                    attempt += 1
                    # honour the provider's Retry-After (per-minute token limits reset within a minute)
                    try: wait = float(e.headers.get("retry-after") or 0)
                    except (TypeError, ValueError): wait = 0
                    pause = min(65, max(wait, 2 ** attempt * (5 if e.code == 429 else 1)))
                    self.usage["retries"] += 1; self.usage["rate_limit_wait_s"] += pause
                    monitor.stats.count("retries")
                    monitor.get("llm").info("retry %d/%d in %.0f s", attempt, self.max_retries, pause)
                    time.sleep(pause); continue
                if e.code == 400 and "tool_use_failed" in detail and attempt < self.max_retries:
                    # Groq rejects a generation it cannot parse as a call to one of request.tools (live 2026-12-05: a
                    # Bengali "go to the kitchen" call to go_to_room, which was in the list). The request itself is valid:
                    # sampling again is the documented remedy.
                    attempt += 1; self.usage["retries"] += 1; monitor.stats.count("retries")
                    monitor.get("llm").warning("%s rejected a tool call it could not parse (tool_use_failed), sampling again", self.provider)
                    time.sleep(1); continue
                raise RuntimeError(f"{self.provider} HTTP {e.code}: {detail}") from None
            except (urllib.error.URLError, TimeoutError, ConnectionError) as e:
                quota.record_error(self.provider, self.model, None, str(e), retrying=attempt < self.max_retries, operation="chat",
                                   key_id=self.key_id if len(self.keys) > 1 else None)
                if len(self.keys) > 1 and self.keys.report(self._slot, quota.classify_error(None, str(e)))["action"] == "switch":
                    continue
                if attempt < self.max_retries:
                    attempt += 1
                    monitor.stats.count("retries")
                    time.sleep(min(30, 2 ** attempt)); continue
                raise RuntimeError(f"{self.provider} request failed: {e}") from None

def openai_tools(mcp_tools):
    return [{"type": "function", "function": {"name": t["name"], "description": t.get("description", ""),
             "parameters": t.get("inputSchema") or {"type": "object", "properties": {}}}} for t in mcp_tools]

def parse_view_command(text):
    """Parse a '/view ...' chat command into camera() MCP args, or return None if `text` is not a view command.

    Forms:  /view                    -> overview
            /view overview|follow|closeup|target|human|demo|reset|free   (free: move the view with the mouse in Webots)
            /view zoom in | /view zoom out | /view zoom <positive number>
            /view zoom in|out|<n> at X Y [Z]   -> zoom toward that point, keeping it in place on screen
            /view target X Y          -> frame the robot and point (X, Y)
            /view <mode> zoom in|out|<n>   -> a framing mode plus a dolly
    Returns (args_dict, error_message). On a parse error, args_dict is None and error_message explains it.
    """
    s = text.strip()
    if not (s == "/view" or s.lower().startswith("/view ") or s.lower().startswith("/camera")):
        return None
    parts = s.split()[1:]                       # drop the leading /view (or /camera)
    MODES = ("overview", "follow", "closeup", "target", "human", "demo", "reset", "free")
    args = {"mode": "overview"}
    if not parts:
        return args, None
    i = 0
    first = parts[0].lower()
    if first == "zoom":
        # zoom-only command; keep the current framing (mode 'zoom' is a no-mode dolly)
        args["mode"] = "zoom"
        if len(parts) < 2:
            return None, "usage: /view zoom in | out | <positive number>"
        args["zoom"] = _parse_zoom_amount(parts[1])
        if args["zoom"] is None:
            return None, f"invalid zoom amount {parts[1]!r}: use in, out or a positive number"
        if len(parts) > 2:
            if parts[2].lower() != "at" or len(parts) not in (5, 6):
                return None, "usage: /view zoom in | out | <n> [at X Y [Z]]"
            try: args["at"] = [float(v) for v in parts[3:]]
            except ValueError: return None, f"the zoom point needs numbers, got {parts[3:]}"
        return args, None
    if first in MODES:
        args["mode"] = first; i = 1
    else:
        return None, f"unknown view mode {parts[0]!r}: use one of {', '.join(MODES)} or 'zoom'"
    if args["mode"] == "target":
        if len(parts) < i + 2:
            return None, "usage: /view target X Y"
        try:
            args["target"] = [float(parts[i]), float(parts[i + 1])]
        except ValueError:
            return None, f"target needs two numbers X Y, got {parts[i:i+2]}"
        i += 2
    # optional trailing 'zoom in|out|<n>'
    if i < len(parts):
        if parts[i].lower() != "zoom":
            return None, f"unexpected {parts[i]!r}; after a mode only 'zoom in|out|<n>' is allowed"
        if len(parts) < i + 2:
            return None, "usage: ... zoom in | out | <positive number>"
        z = _parse_zoom_amount(parts[i + 1])
        if z is None:
            return None, f"invalid zoom amount {parts[i+1]!r}: use in, out or a positive number"
        args["zoom"] = z
    return args, None


def _parse_zoom_amount(tok):
    t = tok.strip().lower()
    if t in ("in", "out"):
        return t
    try:
        v = float(t)
    except ValueError:
        return None
    return v if v > 0 else None


def view_turn(mcp, text, out=print):
    """Handle a '/view ...' command by calling the camera MCP tool directly (NOT through the LLM, so it is never mistaken for a
    robot task). Returns a short human-readable line. Camera is display only: no robot motion, no LLM, no memory change."""
    args, err = parse_view_command(text)
    if args is None:
        return f"view: {err}"
    raw = mcp.call("camera", args)
    try:
        r = json.loads(raw)
    except (ValueError, TypeError):
        return f"view: {raw}"
    if r.get("status") == "error":
        return f"view error: {r.get('detail', 'camera failed')}"
    if not r.get("available", False):
        return f"view: camera not available ({r.get('detail', 'no Webots viewpoint')})"
    bits = [f"mode={r.get('mode') or args['mode']}"]
    if r.get("zoom") is not None:
        zr = r.get("zoom_result") or {}
        bits.append(f"zoom={r['zoom']} (dist {zr.get('distance_before')}->{zr.get('distance_after')})")
    if r.get("builtin_follow") is not None:
        bits.append(f"builtin_follow={r['builtin_follow']}")
    return "view: " + ", ".join(bits)


def run_turn(model, mcp, messages, tools, text, max_steps=25, out=print, memory=False):
    """One user message: let the model call MCP tools until it answers in words. Returns the answer.
    memory=True: the NAO memory brief (recall_memory) is put in front of the request, labelled as advice; live sensors still decide."""
    if memory:
        try:
            brief = json.loads(mcp.call("recall_memory", {})).get("brief")
            if brief: text = f"{brief}\n\nUser request: {text}"; out("  [memory] brief added")
        except (ValueError, AttributeError, KeyError): pass
    messages.append({"role": "user", "content": text})
    for _ in range(max_steps):
        msg = model.ask(messages, tools)
        calls = msg.get("tool_calls") or []
        messages.append({"role": "assistant", "content": msg.get("content") or "", **({"tool_calls": calls} if calls else {})})
        if not calls: return msg.get("content") or ""
        for tc in calls:
            name = tc["function"]["name"]
            try: args = json.loads(tc["function"].get("arguments") or "{}")
            except json.JSONDecodeError: args = {}
            result = mcp.call(name, args)
            try: st = json.loads(result).get("status", "ok")
            except (ValueError, AttributeError): st = "ok"
            out(f"  [MCP] {name} {json.dumps(args)} -> {st}")
            messages.append({"role": "tool", "tool_call_id": tc.get("id", name), "content": result})
    return "(stopped: too many tool calls in one turn)"

def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    server_args = DEFAULT_SERVER_ARGS
    if "--" in argv: i = argv.index("--"); argv, server_args = argv[:i], argv[i + 1:]
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--provider", default="gemini", choices=sorted(BASE_URLS))
    ap.add_argument("--model", default=None)
    ap.add_argument("--base-url", default=None, help=argparse.SUPPRESS)
    ap.add_argument("--once", default=None, help="send one message, print the answer, exit")
    ap.add_argument("--mode", default="auto", choices=("auto", "stepwise", "plan"),
                    help="auto (default): talk, read-only questions, and plan-conditioned actions (meta-tool); stepwise: the model calls tools turn by turn (ReAct-style baseline); plan: every message goes to the meta-tool loop "
                         "(schema-constrained plan -> validate -> execute with guard + verify + repair) via plan_and_execute")
    a = ap.parse_args(argv)
    load_env()
    monitor.setup("chat")
    log = monitor.get("chat")
    try: model = ChatModel(a.provider, a.model, a.base_url)
    except (RuntimeError, ValueError) as e: monitor.error("chat", str(e)); return 2
    try:
        with monitor.timed("mcp", "MCP server start", level=20):
            mcp = McpConnection(server_args)
    except Exception as e:
        monitor.error("mcp", "could not start or reach the MCP server", exc=e, cause=f"{type(e).__name__}: {e}")
        return 1
    print(f"MCP connected: {mcp.server_info['name']} {mcp.server_info['version']}, {len(mcp.tools)} tools "
          f"({' '.join(server_args)}). Model: {a.provider} {model.model}. Mode: {a.mode}")
    try: in_use = [s["id"] for s in model.keys.slots] or None
    except (AttributeError, TypeError): in_use = None
    for line in quota.status_lines(model.provider, model.model, keys=in_use): log.info(line)
    tools = openai_tools(mcp.tools)
    use_memory = any(t["name"] == "recall_memory" for t in mcp.tools)
    from orbit_ros.nao.conversation import Conversation
    conversation = Conversation(model, mcp, tools, mode=a.mode, memory=use_memory)    # the same pipeline voice_chat.py uses
    room_dialog = RoomDialog()
    preview_pending = False

    def handle(text):
        nonlocal preview_pending
        if text.strip().lower() == "/quota":
            return "\n".join(quota.report_lines())
        if text.strip().lower().startswith("/provider"):
            parts = text.split()[1:]
            if len(parts) != 2: return "usage: /provider <provider> <model>   configured alternatives: " + \
                (", ".join(f"{p}/{m}" for p, m in quota.alternatives(model.provider, model.model)) or "none (ORBIT_LLM_FALLBACKS)")
            try: model.switch(parts[0], parts[1], "chosen by the user (/provider)")
            except (ValueError, RuntimeError) as e: return f"not switched: {e}"
            return f"now using {model.provider}/{model.model}"
        if text.strip().lower() == "/view" or text.strip().lower().startswith(("/view ", "/camera")):
            return view_turn(mcp, text)
        if text.strip().lower() == "/preview" or text.strip().lower().startswith("/preview "):
            preview_instruction = text.strip()[len("/preview"):].strip()
            preview_pending = needs_room(preview_instruction)
            room_dialog.pending = preview_pending
            return preview_turn(mcp, text)
        preview_selection = preview_pending and selected_room(text)[0] is not None
        instruction, note = room_dialog.resolve(text)
        if instruction is None:
            return note
        preview_pending = False
        if preview_selection:
            answer = preview_turn(mcp, "/preview " + instruction)
        else:
            answer, language = conversation.handle(instruction, source="text")
            answer = f"[{language}] {answer}"
        return " ".join(part for part in (note, answer) if part)

    def timed_handle(text):
        t0 = time.perf_counter()
        try:
            with quota.attribute(task=f"chat-{int(time.time())}"):
                try:
                    answer = handle(text)
                except RuntimeError as e:
                    alt = quota.alternatives(model.provider, model.model)
                    exhausted = "HTTP 429" in str(e) or "HTTP 5" in str(e) or "request failed" in str(e)
                    policy = quota.switch_policy()
                    if not (exhausted and alt and policy != "off"):
                        if exhausted and alt:
                            log.warning("alternative configured: %s/%s; switch with /provider %s %s", alt[0][0], alt[0][1], alt[0][0], alt[0][1])
                        raise
                    if policy == "ask":
                        try: ok = input(f"\n{model.provider}/{model.model} failed. Switch to {alt[0][0]}/{alt[0][1]} and retry? [y/N] ").strip().lower() == "y"
                        except EOFError: ok = False
                        if not ok: raise
                    model.switch(alt[0][0], alt[0][1], f"{'auto' if policy == 'auto' else 'user-confirmed'} after: {str(e)[:120]}")
                    answer = handle(text)
        except Exception:
            monitor.stats.count("tasks_failed"); raise
        dt = time.perf_counter() - t0
        monitor.stats.count("tasks_ok"); monitor.stats.timing("request", dt)
        log.info("request done in %.1f s", dt)
        return answer

    try:
        if a.once: print(timed_handle(a.once)); return 0
        while True:
            try: text = input("\nyou> ").strip()
            except EOFError: break
            if text.lower() in ("quit", "exit", "q"): break
            if text: print("robot> " + timed_handle(text))
    except RuntimeError as e: monitor.error("chat", "request failed", exc=e, cause=str(e)); return 1
    finally: mcp.close()
    return 0


def plan_turn(mcp, text):
    """Server-side meta-tool loop: call plan_and_execute; print the plan + per-step verdicts; return a short answer."""
    raw = mcp.call("plan_and_execute", {"instruction": text})
    try: payload = json.loads(raw)
    except (ValueError, TypeError): return raw
    res = payload.get("result") or {}
    said = " ".join(res.get("said") or [])
    if payload.get("status") == "deferred":
        return payload.get("message") or said or "Please clarify the request."
    if payload.get("status") in ("error", "rejected") and payload.get("message"):
        return f"{payload['status']}: {payload['message']}"
    plan = res.get("plan") or {}
    if not plan.get("feasible", True):
        print(f"  [plan] REFUSED: {plan.get('refusal_reason')}")
        return plan.get("refusal_reason") or "refused"
    for s in plan.get("steps", []):
        print(f"  [plan] {s.get('status','?'):7} {s.get('id')}: {s.get('tool')}({json.dumps(s.get('args', {}))})")
    m = res.get("metrics") or {}
    print(f"  [plan] status={res.get('status')} success={res.get('success')} "
          f"tool_calls={m.get('tool_calls')} repairs={m.get('repairs')} llm_calls={m.get('llm_calls')}")
    answer = said or f"{res.get('status')} (success={res.get('success')})"
    if not res.get("success") and said:
        answer = f"{res.get('status', payload.get('status', 'failed'))}: {said}"
    return " ".join(part for part in (payload.get("note"), answer) if part)


def preview_turn(mcp, text):
    """Preview a natural-language task without executing any robot action."""
    instruction = text.strip()[len("/preview"):].strip()
    if not instruction:
        return "usage: /preview <task>"
    raw = mcp.call("preview_task", {"instruction": instruction})
    try:
        result = json.loads(raw)
    except (ValueError, TypeError):
        return raw
    if result.get("status") in ("error", "refused", "invalid_plan", "deferred"):
        return f"preview {result['status']}: {result.get('message') or result.get('issues') or 'unable to preview'}"
    for step in result.get("steps", []):
        print(f"  [preview] {step.get('step')}: {step.get('tool')} -> {step.get('status')}")
        for segment in step.get("segments", []):
            if segment.get("status") == "reachable":
                print(f"  [preview]   {segment.get('target')}: {segment.get('distance_m')} m, "
                      f"{len(segment.get('path', []))} waypoints")
            else:
                print(f"  [preview]   {segment.get('target')}: {segment.get('reason')}")
        if step.get("reason"):
            print(f"  [preview]   {step['reason']}")
    answer = (f"preview {result.get('preview_status', result.get('status'))}; estimated walking distance "
              f"{result.get('estimated_walk_m', 0)} m; no movement occurred.")
    return " ".join(part for part in (result.get("note"), answer) if part)


if __name__ == "__main__": sys.exit(main())
