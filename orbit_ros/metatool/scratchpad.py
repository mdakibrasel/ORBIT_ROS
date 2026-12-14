"""Persistent execution scratchpad for the meta-tool executor. Pure code: no robot, no LLM.

The scratchpad is the run's execution memory: the instruction, the current plan (pseudo-code with ticks), every step's
attempts and the observation it produced, each replan with its reason, and the run's final status. It is

- written to disk after every change (atomic replace), so a crash or a client disconnect leaves the last known state,
  and a later conversation turn ("what is left?", "why did it stop?") can read what really happened;
- rendered compactly into the repair/replan prompt, so the planner sees the real observations of the steps already
  run, not only their ticks.

Observations are copied from the tools' own results (status, message, a few small data fields); nothing is invented."""
from __future__ import annotations
import json, os, tempfile, time

OBS_KEYS = ("x", "y", "yaw_deg", "room", "fallen", "placed_at", "placement_error_m", "colour", "from_table", "to_table",
            "distance_m", "visible", "count", "selected")
MAX_MESSAGE = 200


def observation(result):
    """Compact, verbatim summary of a tool result for the scratchpad."""
    r = result if isinstance(result, dict) else {"status": "unknown", "message": str(result)}
    data = r.get("data") if isinstance(r.get("data"), dict) else {}
    obs = {"status": r.get("status"), "message": str(r.get("message", ""))[:MAX_MESSAGE]}
    small = {k: data[k] for k in OBS_KEYS if k in data and isinstance(data[k], (str, int, float, bool, list, type(None)))
             and len(json.dumps(data[k], default=str)) <= 120}
    if small:
        obs["data"] = small
    return obs


class Scratchpad:
    def __init__(self, path=None, instruction=""):
        self.path = path
        self.state = {"schema": "orbit.scratchpad/v1", "instruction": instruction, "status": "planning",
                      "started": time.time(), "updated": time.time(), "goal": "", "revision": 0, "plan": "",
                      "steps": {}, "replans": [], "reused_calls": 0, "final": None}

    # ---- updates ----
    def set_plan(self, plan):
        self.state.update(goal=plan.goal, revision=plan.revision, plan=plan.pseudo_code(), status="executing",
                          plan_json=plan.to_dict())
        for s in plan.steps:
            self.state["steps"].setdefault(s.id, {"tool": s.tool, "args": s.args, "status": s.status, "attempts": []})
        self.save()

    def step(self, s, result, reused=False):
        entry = self.state["steps"].setdefault(s.id, {"tool": s.tool, "args": s.args, "status": s.status, "attempts": []})
        entry["status"] = s.status
        entry["attempts"].append({"t": round(time.time(), 2), "reused": bool(reused), **observation(result)})
        data = (result or {}).get("data") if isinstance(result, dict) else None
        if s.status == "done" and isinstance(data, dict) and len(json.dumps(data, default=str)) <= 2000:
            entry["result_data"] = json.loads(json.dumps(data, default=str))   # kept for ${refs} when a run is resumed
        if reused:
            self.state["reused_calls"] += 1
        self.save()

    def mark(self, s):
        entry = self.state["steps"].setdefault(s.id, {"tool": s.tool, "args": s.args, "status": s.status, "attempts": []})
        entry["status"] = s.status
        self.save()

    def replan(self, reason, kind, accepted, detail=""):
        self.state["replans"].append({"t": round(time.time(), 2), "kind": kind, "reason": str(reason)[:MAX_MESSAGE],
                                      "accepted": bool(accepted), **({"detail": str(detail)[:MAX_MESSAGE]} if detail else {})})
        self.save()

    def finish(self, plan, status, success):
        self.state.update(status=status, final={"success": bool(success), "status": status}, plan=plan.pseudo_code(),
                          revision=plan.revision, plan_json=plan.to_dict())
        self.save()

    # ---- resuming ----
    def resumable(self):
        """The interrupted plan, or None. A run is resumable when it was cancelled, or when it is still marked
        'executing' on disk (the process stopped mid-run). Completed, failed and refused runs are not resumed."""
        return resumable(self.state)

    # ---- views ----
    def render(self, plan, max_steps=12):
        """Compact text for the planner: the plan with ticks, then the last observation of each step that ran."""
        lines = [plan.pseudo_code(), "Observations:"]
        ran = [(sid, e) for sid, e in self.state["steps"].items() if e["attempts"]]
        for sid, e in ran[-max_steps:]:
            last = e["attempts"][-1]
            extra = f" data={json.dumps(last['data'], default=str)}" if last.get("data") else ""
            lines.append(f"  {sid} {e['tool']} -> {last.get('status')}: {last.get('message', '')}{extra}"
                         + (f" (attempt {len(e['attempts'])})" if len(e["attempts"]) > 1 else ""))
        if self.state["replans"]:
            lines.append("Replans: " + "; ".join(f"{r['kind']}: {r['reason']}" for r in self.state["replans"][-4:]))
        return "\n".join(lines)

    def to_dict(self):
        return json.loads(json.dumps(self.state, default=str))

    # ---- persistence ----
    def save(self):
        self.state["updated"] = time.time()
        if not self.path:
            return
        try:
            d = os.path.dirname(os.path.abspath(self.path))
            os.makedirs(d, exist_ok=True)
            fd, tmp = tempfile.mkstemp(dir=d, prefix=".scratchpad_", suffix=".json")
            with os.fdopen(fd, "w", encoding="utf-8") as fh:
                json.dump(self.state, fh, default=str, indent=1)
            os.replace(tmp, self.path)
        except OSError:
            pass                                      # the scratchpad must never stop the robot's task


def load(path):
    try:
        with open(path, encoding="utf-8") as fh:
            return json.load(fh)
    except (OSError, ValueError):
        return None


def resumable(state):
    """{plan, results, instruction} for a cancelled or interrupted run in a scratchpad state, else None."""
    if not isinstance(state, dict) or state.get("status") not in ("cancelled", "executing") or not state.get("plan_json"):
        return None
    plan = json.loads(json.dumps(state["plan_json"]))
    recorded = state.get("steps", {})
    for st in plan.get("steps", []):
        st["status"] = recorded.get(st.get("id"), {}).get("status", st.get("status", "pending"))
    if not any(st["status"] not in ("done", "skipped") for st in plan.get("steps", [])):
        return None
    results = {sid: dict(e["result_data"], status="ok") for sid, e in recorded.items()
               if e.get("status") == "done" and isinstance(e.get("result_data"), dict)}
    return {"plan": plan, "results": results, "instruction": state.get("instruction", "")}
