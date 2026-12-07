r"""Controlled live comparison: ReAct-style stepwise tool calling vs the plan-conditioned meta-tool path (mode "auto").

Both configurations use the SAME conversation pipeline (orbit_ros.nao.conversation, as orbit_chat.py / voice_chat.py), the SAME
real MCP server (orbit_mcp_server.py over stdio), the SAME model and the SAME live Webots house. Every trial starts from the
same scene (load_scene, a setup step that is not counted). Success is judged from the robot's measured state after the trial
(pose, room, motion), never from the model's words alone.

Measured per trial (nothing estimated):
  - LLM: calls, prompt/completion tokens (provider `usage`), request latency, rate-limit waiting (kept apart) for the client
    model AND for the server-side planner (plan_and_execute metrics);
  - tools: client-visible MCP calls, robot-tool calls inside the meta-tool, repeated identical calls, invalid/failed calls;
  - resources: wall time; CPU seconds and peak RSS of this client, of the MCP server process and of Webots; GPU utilisation
    and board power from nvidia-smi sampled every 0.5 s, integrated to GPU energy (J). CPU package energy is not readable on this
    machine and is not reported;
  - money: tokens x configs/pricing.json (a model without a dated entry is reported as unknown, never guessed).

    .venv\Scripts\python.exe tools\cost_experiment.py --modes stepwise auto --repeats 3 --out results_experiments\cost_<stamp>
"""
from __future__ import annotations
import argparse, json, math, os, subprocess, sys, threading, time
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

# (id, message, kind, expected) kind: info | nav | roundtrip | noop | refuse
TASKS = [
    ("T1_where", "Where are you right now?", "info", "living_room"),
    ("T2_kitchen", "Go to the kitchen.", "nav", "kitchen"),
    ("T3_roundtrip", "Go to the bedroom, then come back to the living room.", "roundtrip", "living_room"),
    ("T4_redbox", "Which table has the red box of table 1 now?", "noop", "1"),
    ("T5_ambiguous", "Move the box to the other table.", "noop", None),
    ("T6_bengali_kitchen", "রান্নাঘরে যাও", "nav", "kitchen"),
]
FAILED = ("rejected", "error", "vetoed", "failed", "blocked", "refused")


class GpuSampler(threading.Thread):
    def __init__(self, period=0.5):
        super().__init__(daemon=True); self.period, self.samples, self.stop_flag = period, [], False

    def run(self):
        while not self.stop_flag:
            try:
                out = subprocess.run(["nvidia-smi", "--query-gpu=utilization.gpu,power.draw", "--format=csv,noheader,nounits"],
                                     capture_output=True, text=True, timeout=5).stdout.strip().splitlines()[0]
                util, power = (float(v) for v in out.split(","))
                self.samples.append((time.perf_counter(), util, power))
            except (OSError, ValueError, IndexError, subprocess.SubprocessError):
                pass
            time.sleep(self.period)

    def summary(self):
        s = self.samples
        if len(s) < 2: return {"gpu_samples": len(s)}
        energy = sum((b[0] - a[0]) * (a[2] + b[2]) / 2 for a, b in zip(s, s[1:]))
        return {"gpu_samples": len(s), "gpu_util_mean_pct": round(sum(x[1] for x in s) / len(s), 1),
                "gpu_power_mean_w": round(sum(x[2] for x in s) / len(s), 2), "gpu_energy_j": round(energy, 1)}


def proc_stats(procs):
    out = {}
    for name, p in procs.items():
        try:
            t = p.cpu_times(); out[name] = {"cpu_s": t.user + t.system, "rss_mb": p.memory_info().rss / 2**20}
        except Exception:
            out[name] = {"cpu_s": float("nan"), "rss_mb": float("nan")}
    return out


def webots_process():
    """The Webots instance this experiment drives: the one listening on the controller port (orbit_ros.ports).
    Several Webots instances can run at once; taking the first one would measure the wrong simulator."""
    import psutil, re
    from orbit_ros import ports
    port = str(ports.endpoint()[1])
    first = None
    for p in psutil.process_iter(["name", "cmdline"]):
        if (p.info["name"] or "").lower().startswith("webots-bin"):
            first = first or p
            if f"--port={port}" in " ".join(p.info["cmdline"] or []):
                return p
    return first


class CountingMcp:
    """Wraps the MCP connection: counts every client-visible tool call; keeps plan_and_execute payloads."""
    def __init__(self, mcp):
        self.m, self.instructions, self.tools = mcp, mcp.instructions, mcp.tools
        self.reset()

    def reset(self):
        self.calls, self.plans = [], []

    def call(self, name, args):
        raw = self.m.call(name, args)
        try: payload = json.loads(raw)
        except (ValueError, TypeError): payload = {}
        self.calls.append((name, json.dumps(args or {}, sort_keys=True), str(payload.get("status", "ok"))))
        if name == "plan_and_execute":
            self.plans.append(payload)
        return raw


def tool_metrics(cm):
    robot = [(n, a, s) for n, a, s in cm.calls if n not in ("plan_and_execute",)]
    inner = []
    planner = {"llm_calls": 0, "prompt_tokens": 0, "completion_tokens": 0, "llm_latency_s": 0.0, "repairs": 0,
               "observation_replans": 0, "reused_calls": 0, "drift_rejected": 0, "loop_blocked": 0}
    for p in cm.plans:
        res = p.get("result") or {}
        for st in res.get("steps") or []:
            inner.append((st.get("tool"), json.dumps(next((x.get("args") for x in (res.get("plan") or {}).get("steps", [])
                                                           if x.get("id") == st.get("id")), {}), sort_keys=True),
                          str(st.get("result_status") or st.get("status"))))
        m = res.get("metrics") or {}
        tok = m.get("llm_tokens") or {}
        planner["llm_calls"] += int(m.get("llm_calls") or 0)
        planner["prompt_tokens"] += int(tok.get("prompt_tokens") or 0)
        planner["completion_tokens"] += int(tok.get("completion_tokens") or 0)
        planner["llm_latency_s"] += float(m.get("llm_latency_s") or 0)
        for k in ("repairs", "observation_replans", "reused_calls", "drift_rejected", "loop_blocked"):
            planner[k] += int(m.get(k) or 0)
    every = robot + inner
    seen, repeated = set(), 0
    for c in every:
        key = (c[0], c[1])
        if key in seen: repeated += 1
        seen.add(key)
    invalid = sum(1 for c in every if c[2] in FAILED)
    return {"client_mcp_calls": len(cm.calls), "robot_tool_calls": len(every), "repeated_calls": repeated,
            "invalid_calls": invalid, "tools_used": [c[0] for c in every], "tool_results": every, "planner": planner}


MOVES = ("go_to_room", "go_to", "plan_tasks", "run_plan", "tour_house", "patrol_rooms")


def judge(kind, expected, before, after, answer, tools_used, tool_results=()):
    moved = math.hypot(after["x"] - before["x"], after["y"] - before["y"]) > 0.15
    if kind == "info":
        return (not moved) and expected.replace("_", " ") in answer.lower().replace("_", " ")
    if kind == "nav":
        return after["room"] == expected and not after["fallen"]
    if kind == "roundtrip":
        # back where it started AND the outward leg really happened: a movement call that came back "ok" and named the
        # bedroom (or a tour). Until 2026-12-05 any movement call counted, so a round trip whose first walk failed and left
        # the robot standing at home was scored a success.
        return after["room"] == expected and not after["fallen"] and any(
            n in MOVES and st == "ok" and ("bedroom" in a or n in ("tour_house", "patrol_rooms")) for n, a, st in tool_results)
    if kind == "noop":
        return not moved and (expected is None or expected in answer)
    return False


def main(argv=None):
    import psutil
    from orbit_ros.env_config import load_env
    from orbit_chat import ChatModel, McpConnection, openai_tools, DEFAULT_SERVER_ARGS
    from orbit_ros.nao.conversation import Conversation
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--provider", default="groq"); ap.add_argument("--model", default=None)
    ap.add_argument("--modes", nargs="+", default=["stepwise", "auto"]); ap.add_argument("--repeats", type=int, default=3)
    ap.add_argument("--tasks", nargs="*", default=None); ap.add_argument("--out", required=True)
    ap.add_argument("--pause", type=float, default=20.0, help="seconds between trials (free-tier per-minute token budget)")
    ap.add_argument("--only", nargs="*", default=None, metavar="REP/TASK/MODE",
                    help="run only these trials (e.g. 2/T2_kitchen/auto): completes a run whose trials hit a provider quota")
    a = ap.parse_args(argv)
    load_env(); os.makedirs(a.out, exist_ok=True)
    model = ChatModel(a.provider, a.model)
    mcp = McpConnection(DEFAULT_SERVER_ARGS)
    cm = CountingMcp(mcp)
    tools = openai_tools(mcp.tools)
    procs = {"client": psutil.Process(), "mcp_server": psutil.Process(mcp.c.p.pid)}
    wb = webots_process()
    if wb is not None: procs["webots"] = wb
    tasks = [t for t in TASKS if not a.tasks or t[0] in a.tasks]
    rows_path = os.path.join(a.out, "trials.jsonl")
    meta = {"started": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()), "provider": a.provider, "model": model.model,
            "modes": a.modes, "repeats": a.repeats, "tasks": tasks, "python": sys.version.split()[0],
            "cpu_count": psutil.cpu_count(), "ram_gib": round(psutil.virtual_memory().total / 2**30, 1),
            "mcp_tools": len(mcp.tools), "only": a.only}
    json.dump(meta, open(os.path.join(a.out, "meta.json"), "w", encoding="utf-8"), indent=1, ensure_ascii=False)
    print(json.dumps(meta, ensure_ascii=False)[:400], flush=True)
    try:
        for rep in range(a.repeats):
            for task_id, text, kind, expected in tasks:
                for mode in a.modes:                     # interleaved: both modes see the same conditions in each round
                    if a.only and f"{rep}/{task_id}/{mode}" not in a.only: continue
                    cm.reset(); cm.m.call("load_scene", {"scene": "living_room"}); time.sleep(1)
                    before = json.loads(cm.m.call("get_pose", {})).get("data") or json.loads(cm.m.call("get_pose", {}))
                    conv = Conversation(model, cm, tools, mode=mode, memory=False, out=lambda *_: None)
                    model.reset_usage(); cm.reset()
                    gpu = GpuSampler(); gpu.start()
                    s0, t0 = proc_stats(procs), time.perf_counter()
                    error = None
                    from orbit_ros import quota
                    try:
                        with quota.attribute(trial=f"{os.path.basename(a.out)}:{rep}/{task_id}/{mode}"):
                            answer, lang = conv.handle(text)
                    except Exception as exc:              # a provider/transport failure is an infrastructure error, reported
                        answer, lang, error = "", None, f"{type(exc).__name__}: {exc}"[:300]
                    wall = time.perf_counter() - t0; s1 = proc_stats(procs)
                    gpu.stop_flag = True; gpu.join(timeout=3)
                    tm = tool_metrics(cm)
                    raw_after = json.loads(cm.m.call("get_pose", {}))
                    after = raw_after.get("data") or raw_after
                    row = {"rep": rep, "task": task_id, "mode": mode, "text": text, "answer": answer[:400], "lang": lang,
                           "route": getattr(conv, "last_route", None), "error": error,
                           "success": (error is None) and judge(kind, expected, before, after, answer, tm["tools_used"], tm["tool_results"]),
                           "wall_s": round(wall, 2), "before": before, "after": after,
                           "client_llm": dict(model.usage), "client_key_id": model.key_id,
                           "client_keys": model.keys.status() if len(model.keys) > 1 else None, **{k: v for k, v in tm.items() if k not in ("tools_used", "tool_results")},
                           "tools_used": tm["tools_used"],
                           "resources": {n: {"cpu_s": round(s1[n]["cpu_s"] - s0[n]["cpu_s"], 3), "rss_mb_end": round(s1[n]["rss_mb"], 1)}
                                         for n in procs},
                           "gpu": gpu.summary()}
                    with open(rows_path, "a", encoding="utf-8") as fh:
                        fh.write(json.dumps(row, ensure_ascii=False, default=str) + "\n")
                    print(json.dumps({k: row[k] for k in ("rep", "task", "mode", "route", "success", "wall_s", "error")},
                                     ensure_ascii=False), flush=True)
                    time.sleep(a.pause)
    finally:
        mcp.close()


if __name__ == "__main__":
    sys.exit(main())
