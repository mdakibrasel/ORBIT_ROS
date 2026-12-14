"""Run a manifest-defined ORBIT experiment.

When ``scenario.actions`` is present, each action is executed through
``HumanoidSession.robot_call``. No direct backend method is used, so argument
validation and the deterministic safety guard remain authoritative.
"""
from __future__ import annotations
import argparse, json, os, sys, time, uuid

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

from orbit_ros.nao.experiment_manifest import validate
from orbit_ros.nao.humanoid import HumanoidSession, HUMANOID_TOOLS
from orbit_ros.nao.nao_memory import NaoMemory
from orbit_ros.nao.screenshot import ScreenshotError, capture_session


def _memory_path(value):
    if not value:
        return None
    path = os.path.expanduser(str(value))
    return path if os.path.isabs(path) else os.path.join(ROOT, path)


def _capture_checkpoint(session, stage, experiment_id, scenario, instruction,
                        tool, execution_status, result, provider, model):
    try:
        capture = capture_session(
            session, category="03_Robot_Execution", scenario=scenario,
            instruction=instruction, tool=tool, execution_status=execution_status,
            result=result, label=stage, llm_provider=provider, llm_model=model,
            experiment_id=experiment_id)
    except (OSError, RuntimeError, ValueError, ScreenshotError) as exc:
        return {"stage": stage, "experiment_id": experiment_id, "status": "error",
                "message": f"{type(exc).__name__}: {exc}"}
    return {"stage": stage, "experiment_id": experiment_id, "status": capture["status"],
            "screenshot": capture["screenshot"], "metadata": capture["metadata"]}


def _execute_actions(session, actions, timeout_s, on_action=None, provider=None, model=None, max_repairs=3):
    started = time.monotonic()
    records, failures = [], []
    from orbit_ros.nao.mcp_server import HumanoidMcpServer
    from orbit_ros.metatool.executor import Config
    from orbit_ros.metatool.guard import Budget
    mcp = HumanoidMcpServer(
        session, "experiment-runner",
        metatool_config=Config(budget=Budget(repairs=max_repairs)))
    for index, action in enumerate(actions):
        if time.monotonic() - started >= timeout_s:
            failures.append({"index": index, "reason": "experiment timeout", "timed_out": True})
            break
        tool = action["tool"]
        args = dict(action.get("args") or {})
        if tool in ("execute_plan", "plan_and_execute"):
            if provider and "provider" not in args: args["provider"] = provider
            if model and "model" not in args: args["model"] = model
        before = session._pose()
        if tool == "coordinate_agents":
            coordinator, _is_error = mcp.call_tool(tool, args)
            nested = coordinator.get("agents", {}).get("execution", {})
            nested_result = nested.get("result", {})
            status = nested_result.get("status", nested.get("status", coordinator.get("status")))
            result = {
                "status": status,
                "message": nested_result.get("message", "coordinator result"),
                "data": coordinator,
            }
        elif tool in ("execute_plan", "plan_and_execute"):
            result, _is_error = mcp.call_tool(tool, args)
        elif tool not in HUMANOID_TOOLS:
            result = {"status": "rejected", "message": f"unknown humanoid tool: {tool}"}
        else:
            result, _is_error = mcp.call_tool(tool, args)
        after = session._pose()
        record = {"index": index, "tool": tool, "args": args,
                  "before": before, "result": result, "after": after}
        if on_action:
            record["evidence"] = on_action(index, action, result)
        records.append(record)
        timed_out = time.monotonic() - started >= timeout_s
        if result.get("status") != "ok":
            failures.append({"index": index, "tool": tool,
                             "status": result.get("status"),
                             "message": result.get("message", "")})
        if timed_out:
            failures.append({"index": index, "tool": tool, "reason": "experiment timeout during action",
                             "timed_out": True})
            break
        if result.get("status") != "ok":
            break
    return records, failures


def run(manifest_path, out_dir=None):
    with open(manifest_path, "r", encoding="utf-8") as f:
        raw = json.load(f)
    ok, issues, manifest = validate(raw)
    if not ok:
        return {"status": "rejected", "issues": issues}
    if manifest["scenario"].get("sim", "fake") == "webots":
        from orbit_mcp_server import _WebotsControllerLock

        controller_lock = _WebotsControllerLock().acquire()
        try:
            return _run_validated(manifest, out_dir)
        finally:
            controller_lock.release()
    return _run_validated(manifest, out_dir)


def _run_validated(manifest, out_dir=None):
    scenario = manifest["scenario"]
    sim = scenario.get("sim", "fake")
    start_room = scenario.get("start_room", "living_room")
    instruction = scenario.get("instruction", "")
    planner = manifest.get("planner") or {}
    actions = list(scenario.get("actions") or [])
    if not actions and planner.get("mode") == "closed_loop" and instruction.strip():
        actions = [{"tool": "plan_and_execute", "args": {"instruction": instruction}}]
    limits = manifest["limits"]
    provider = planner.get("provider")
    model = planner.get("model")
    if any(action["tool"] in ("execute_plan", "plan_and_execute") for action in actions):
        provider = provider or os.getenv("ORBIT_PROVIDER", "groq")
        model = model or os.getenv(provider.upper() + "_MODEL")
    experiment_id = uuid.uuid4().hex
    trial_started = time.monotonic()
    memory = None
    if manifest["memory"].get("enabled"):
        memory = NaoMemory(_memory_path(scenario.get("memory_db")) or
                           os.path.join(ROOT, "results_experiments", "nao_memory.db"),
                           retrieval_enabled=bool(manifest["memory"].get("retrieval", True)),
                           write_after_task=bool(manifest["memory"].get("write", True)))
    session = HumanoidSession(sim=sim, max_calls=int(limits["max_tool_calls"]),
                              log_dir=False, memory=memory)
    session.load_scene(start_room)
    start = session._pose()
    evidence = []
    if sim == "webots":
        initial = _capture_checkpoint(
            session, "initial", experiment_id, manifest["name"], instruction,
            None, "IN PROGRESS", None, provider, model)
        evidence.append(initial)
    graph = session.scene_graph(include_memory=bool(manifest["memory"].get("enabled")))

    def capture_action(index, action, result):
        if sim != "webots":
            return None
        checkpoint = _capture_checkpoint(
            session, f"action-{index + 1:02d}", experiment_id, manifest["name"],
            instruction, action["tool"], str(result.get("status", "UNKNOWN")),
            result, provider, model)
        evidence.append(checkpoint)
        return checkpoint

    action_records, failures = _execute_actions(
        session, actions, float(limits["timeout_s"]), capture_action, provider, model,
        max_repairs=int(limits["max_repairs"])) if actions else ([], [])
    executed = bool(action_records)
    timed_out = any(failure.get("timed_out") for failure in failures)
    execution_status = ("timed_out" if timed_out else
                        "completed" if executed and not failures else
                        "failed" if failures else "not_executed")
    final = session._pose()
    if sim == "webots":
        final_evidence = _capture_checkpoint(
            session, "final", experiment_id, manifest["name"], instruction,
            action_records[-1]["tool"] if action_records else None,
            execution_status, action_records[-1]["result"] if action_records else None,
            provider, model)
        evidence.append(final_evidence)
    if executed and memory is not None:
        session.record_episode(
            instruction or manifest["name"],
            {"status": "ok" if execution_status == "completed" else "failed",
             "_tool": action_records[-1]["tool"]},
            experiment=manifest["name"], scenario=scenario, start=start,
            planned=actions, feedback=failures, provenance="experiment_manifest/v1")

    trial = {
        "schema": "orbit.experiment_trial/v1",
        "experiment_id": experiment_id,
        "llm_provider": provider,
        "llm_model": model,
        "manifest": manifest,
        "instruction": instruction,
        "start_pose": start,
        "scene": graph,
        "status": "ok" if execution_status in ("completed", "not_executed") else "failed",
        "execution_status": execution_status,
        "executed": executed,
        "actions": action_records,
        "evidence": evidence,
        "evidence_status": (
            "not_applicable" if sim != "webots" else
            "captured" if evidence and all(item["status"] == "ok" for item in evidence) else
            "capture_failed"
        ),
        "replans": session.replans,
        "failures": failures,
        "final_pose": final,
        "metrics": {
            "success": execution_status == "completed",
            "replans": session.replans,
            "execution_time_s": round(time.monotonic() - trial_started, 3),
            "tool_calls": session.calls.get("total", 0),
        },
    }

    out_dir = out_dir or os.path.join(ROOT, "results_experiments",
                                      manifest["name"] + "_" + time.strftime("%Y%m%dT%H%M%SZ", time.gmtime()) +
                                      "_" + experiment_id[:8])
    os.makedirs(out_dir, exist_ok=True)
    path = os.path.join(out_dir, "trial.json")
    with open(path, "w", encoding="utf-8") as f:
        json.dump(trial, f, indent=2, ensure_ascii=False, default=str)
    return {"status": "ok", "trial": trial, "path": path}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("manifest")
    ap.add_argument("--out", default=None)
    args = ap.parse_args()
    result = run(args.manifest, args.out)
    print(json.dumps(result, indent=2, default=str))
    return 0 if result["status"] == "ok" else 2


if __name__ == "__main__":
    raise SystemExit(main())
