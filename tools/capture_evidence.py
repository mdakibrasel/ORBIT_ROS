"""Capture genuine Webots screenshots and sidecar metadata.

Examples:
  python tools/capture_evidence.py capture --category 01_Webots_Environment
  python tools/capture_evidence.py watch --interval 5 --duration 30
  python tools/capture_evidence.py task --tool go_to_room --args '{"room":"kitchen"}'
  python tools/capture_evidence.py export
"""
from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import time
import uuid

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

from orbit_ros.nao.humanoid import HumanoidSession
from orbit_ros.nao.screenshot import CATEGORIES, ScreenshotError, capture_session, export_manifest



def execute_task_tool(session, tool, tool_args):
    """Dispatch a robot or humanoid session tool through its guarded path."""
    if tool == "coordinate_agents":
        from orbit_ros.nao.robot_agents import MultiAgentCoordinator
        return MultiAgentCoordinator(session).coordinate(
            str(tool_args.get("instruction", "")),
            execute=bool(tool_args.get("execute", False)),
        )
    if tool == "camera":
        return session.camera(
            mode=tool_args.get("mode", "overview"),
            zoom=tool_args.get("zoom"),
            target=tool_args.get("target"),
        )
    return session.robot_call(tool, tool_args)


def task_execution_status(tool, tool_args, result):
    """Return the effective status, including nested guarded session actions."""
    if tool == "coordinate_agents" and bool(tool_args.get("execute", False)):
        execution = ((result.get("agents") or {}).get("execution") or {})
        return execution.get("status", "rejected")
    if tool == "coordinate_agents":
        return "NOT TESTED"
    return result.get("status", "UNKNOWN")


def main(argv=None):
    cli_args = list(sys.argv[1:] if argv is None else argv)
    parser = argparse.ArgumentParser()
    parser.add_argument("mode", choices=("capture", "watch", "task", "export"))
    parser.add_argument("--category", choices=CATEGORIES, default="01_Webots_Environment")
    parser.add_argument("--scenario", default="manual")
    parser.add_argument("--start-room")
    parser.add_argument("--instruction")
    parser.add_argument("--tool")
    parser.add_argument("--provider")
    parser.add_argument("--model")
    parser.add_argument("--experiment-id")
    parser.add_argument("--label", default="webots")
    parser.add_argument("--interval", type=float, default=5.0)
    parser.add_argument("--duration", type=float, default=0.0)
    parser.add_argument("--args", default="{}")
    parser.add_argument("--worker", action="store_true", help=argparse.SUPPRESS)
    args = parser.parse_args(cli_args)
    if args.mode == "export":
        print(json.dumps(export_manifest(), indent=2))
        return 0
    args.experiment_id = str(args.experiment_id or "").strip() or uuid.uuid4().hex
    if args.interval <= 0 or args.duration < 0:
        parser.error("--interval must be positive and --duration cannot be negative")
    if not args.worker:
        worker_args = [sys.executable, os.path.abspath(__file__), *cli_args]
        if not any(arg == "--experiment-id" or arg.startswith("--experiment-id=") for arg in cli_args):
            worker_args.extend(("--experiment-id", args.experiment_id))
        worker_args.append("--worker")
        child = subprocess.run(
            worker_args,
            capture_output=True, text=True, check=False,
        )
        if child.stdout:
            print(child.stdout, end="")
        if child.returncode != 0:
            # A task may have captured genuine before/after/failure evidence
            # while returning a rejected tool result; preserve that result.
            if '"before"' not in child.stdout or '"after"' not in child.stdout:
                detail = child.stderr.strip().splitlines()[-1] if child.stderr.strip() else "Webots capture worker exited without evidence"
                print(json.dumps({"status": "NOT TESTED", "message": detail}))
        return child.returncode
    try:
        session = HumanoidSession(sim="webots", log_dir=False, memory=False, attach_existing=True)
        if args.mode == "capture":
            print(json.dumps(capture_session(session, args.category, args.scenario,
                                              args.instruction, args.tool, label=args.label,
                                              llm_provider=args.provider, llm_model=args.model,
                                              experiment_id=args.experiment_id),
                             indent=2, default=str))
            return 0
        if args.mode == "task":
            if not args.tool:
                parser.error("task mode requires --tool")
            try:
                tool_args = json.loads(args.args)
            except json.JSONDecodeError as exc:
                parser.error(f"--args must be JSON: {exc}")
            if not isinstance(tool_args, dict):
                parser.error("--args must decode to a JSON object")
            if args.start_room:
                session.load_scene(args.start_room)
            before = capture_session(session, "03_Robot_Execution", args.scenario,
                                     args.instruction, args.tool, "BEFORE", label="before",
                                     llm_provider=args.provider, llm_model=args.model,
                                     experiment_id=args.experiment_id)
            result = execute_task_tool(session, args.tool, tool_args)
            effective_status = task_execution_status(args.tool, tool_args, result)
            after = capture_session(session, "03_Robot_Execution", args.scenario,
                                    args.instruction, args.tool, effective_status,
                                    result=result, label="after",
                                    llm_provider=args.provider, llm_model=args.model,
                                    experiment_id=args.experiment_id)
            safety = None
            if effective_status != "ok":
                safety = capture_session(session, "05_Safety_and_Recovery", args.scenario,
                                         args.instruction, args.tool, effective_status,
                                         result=result, label="failure",
                                         llm_provider=args.provider, llm_model=args.model,
                                         experiment_id=args.experiment_id)
            print(json.dumps({"status": effective_status, "experiment_id": args.experiment_id, "result": result,
                              "before": before, "after": after, "safety": safety},
                             indent=2, default=str))
            return 0 if effective_status == "ok" else 3
        deadline = time.monotonic() + args.duration if args.duration else None
        count = 0
        while deadline is None or time.monotonic() < deadline:
            capture_session(session, args.category, args.scenario, args.instruction,
                            args.tool, label=args.label,
                            llm_provider=args.provider, llm_model=args.model,
                            experiment_id=args.experiment_id)
            count += 1
            if deadline is None:
                time.sleep(args.interval)
            else:
                time.sleep(min(args.interval, max(0, deadline - time.monotonic())))
        print(json.dumps({"status": "ok", "experiment_id": args.experiment_id,
                          "captures": count}, indent=2))
        return 0
    except KeyboardInterrupt:
        print(json.dumps({"status": "stopped", "reason": "keyboard interrupt"}))
        return 0
    except (ScreenshotError, OSError, RuntimeError, SystemExit) as exc:
        print(json.dumps({"status": "NOT TESTED", "message": str(exc)}))
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
