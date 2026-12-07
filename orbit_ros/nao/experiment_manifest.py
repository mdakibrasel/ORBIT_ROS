"""Reproducible experiment-manifest helpers.

Manifests describe an experiment and, when actions are supplied, the exact
guarded action sequence to execute. They record scenario, planner, memory,
limits and metrics so repeated trials can be compared.
"""
from __future__ import annotations
import hashlib, json, os, time

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))   # repository root
SCHEMA = "orbit.experiment_manifest/v1"


def normalize(manifest):
    if not isinstance(manifest, dict):
        raise ValueError("manifest must be a JSON object")
    data = {
        "schema": SCHEMA,
        "name": str(manifest.get("name") or "orbit-experiment").strip(),
        "scenario": dict(manifest.get("scenario") or {}),
        "planner": dict(manifest.get("planner") or {}),
        "memory": dict(manifest.get("memory") or {}),
        "limits": dict(manifest.get("limits") or {}),
        "evaluation": dict(manifest.get("evaluation") or {}),
        "seed": manifest.get("seed"),
        "created_at": manifest.get("created_at") or time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
    }
    data["planner"].setdefault("mode", "scripted")
    data["memory"].setdefault("enabled", False)
    data["limits"].setdefault("max_tool_calls", 500)
    data["limits"].setdefault("max_repairs", 3)
    data["limits"].setdefault("timeout_s", 900)
    data["evaluation"].setdefault("metrics", [
        "success", "goal_conditioned_success", "spl",
        "true_collisions", "execution_time_s", "replans",
    ])
    return data


def validate(manifest):
    issues = []
    try:
        data = normalize(manifest)
    except Exception as e:
        return False, [str(e)], None
    if not data["name"]:
        issues.append("name must be non-empty")
    if not data["scenario"]:
        issues.append("scenario must contain configuration")
    instruction = data["scenario"].get("instruction")
    if instruction is not None and not isinstance(instruction, str):
        issues.append("scenario.instruction must be a string")
    for key in ("mode", "provider", "model"):
        value = data["planner"].get(key)
        if value is not None and not isinstance(value, str):
            issues.append(f"planner.{key} must be a string or null")
    if not isinstance(data["seed"], (int, str, type(None))):
        issues.append("seed must be an integer, string or null")
    for key in ("max_tool_calls", "timeout_s"):
        value = data["limits"].get(key)
        if isinstance(value, bool) or not isinstance(value, (int, float)) or value <= 0:
            issues.append(f"limits.{key} must be a positive number")
    repairs = data["limits"].get("max_repairs")
    if isinstance(repairs, bool) or not isinstance(repairs, int) or repairs < 0:
        issues.append("limits.max_repairs must be a non-negative integer")
    if not isinstance(data["memory"].get("enabled"), bool):
        issues.append("memory.enabled must be boolean")
    actions = data["scenario"].get("actions")
    if actions is not None:
        if not isinstance(actions, list):
            issues.append("scenario.actions must be a list")
        else:
            for i, action in enumerate(actions):
                if not isinstance(action, dict) or not isinstance(action.get("tool"), str) or not action.get("tool"):
                    issues.append(f"scenario.actions[{i}] must contain a non-empty tool")
                elif "args" in action and not isinstance(action["args"], dict):
                    issues.append(f"scenario.actions[{i}].args must be an object")
    return not issues, issues, data


def canonical(data):
    return json.dumps(data, sort_keys=True, separators=(",", ":"), ensure_ascii=False)


def fingerprint(data):
    return hashlib.sha256(canonical(data).encode("utf-8")).hexdigest()


def save_manifest(manifest, directory=None):
    ok, issues, data = validate(manifest)
    if not ok:
        return {"status": "rejected", "issues": issues}
    out_dir = directory or os.path.join(ROOT, "results_experiments")
    os.makedirs(out_dir, exist_ok=True)
    data["fingerprint"] = fingerprint(data)
    name = "".join(c if c.isalnum() or c in "-_" else "_" for c in data["name"])[:80]
    stamp = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime())
    path = os.path.join(out_dir, f"{name}_{stamp}.json")
    with open(path, "w", encoding="utf-8") as f:
        json.dump(data, f, indent=2, sort_keys=True)
    return {"status": "ok", "manifest": data, "path": path}
