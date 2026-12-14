"""Evidence provenance validation for live and test artifacts."""
from __future__ import annotations

LIVE_STATUSES = ("LIVE VERIFIED", "FAILED", "NOT TESTED")


def validate_live_evidence(record):
    if not isinstance(record, dict):
        return False, ["record must be a JSON object"]
    required = (
        "feature", "tested_at", "webots", "world", "mcp_tool",
        "initial_pose", "final_pose", "status", "result",
        "evidence_paths",
    )
    issues = [f"missing:{key}" for key in required if key not in record]
    if record.get("status") not in LIVE_STATUSES:
        issues.append("status must be LIVE VERIFIED, FAILED, or NOT TESTED")
    if record.get("status") == "LIVE VERIFIED":
        if not record.get("initial_pose"):
            issues.append("LIVE VERIFIED evidence requires initial_pose")
        if not record.get("final_pose"):
            issues.append("LIVE VERIFIED evidence requires final_pose")
        if record.get("real_webots") is not True:
            issues.append("LIVE VERIFIED evidence requires real_webots=true")
    if record.get("fake_sim") is True:
        issues.append("fake_sim evidence cannot be LIVE VERIFIED")
    if record.get("mocks_used") is True:
        issues.append("mock evidence cannot be LIVE VERIFIED")
    return not issues, issues


def live_result(feature, tool, initial_pose=None, final_pose=None, status="NOT TESTED",
                result=None, evidence_paths=None, tested_at=None, webots="unknown",
                world=None, real_webots=False, fake_sim=False, mocks_used=False):
    return {
        "feature": feature,
        "tested_at": tested_at,
        "webots": webots,
        "world": world,
        "mcp_tool": tool,
        "initial_pose": initial_pose,
        "final_pose": final_pose,
        "status": status,
        "result": result,
        "evidence_paths": evidence_paths or [],
        "real_webots": real_webots,
        "fake_sim": fake_sim,
        "mocks_used": mocks_used,
    }
