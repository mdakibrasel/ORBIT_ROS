"""Specialist-agent coordination layer for ORBIT.

This module coordinates focused modules over existing session observations.
The default mode is advisory. Optional single-step execution is delegated to
``HumanoidSession.robot_call``, so the existing deterministic guard remains
authoritative.
"""
from __future__ import annotations


class PerceptionAgent:
    def observe(self, session):
        pose = session._pose()
        visible = session.visible_items()
        scan = session._t_scan_obstacles()["data"]
        return {"pose": pose, "visible": visible, "obstacles": scan}


class NavigationAgent:
    def recommend(self, session, instruction):
        text = str(instruction or "").lower()
        for room in ("kitchen", "bedroom", "bathroom", "living_room"):
            if room in text:
                return {"action": "go_to_room", "args": {"room": room}}
        for label in sorted({it["label"] for it in __import__("orbit_ros.nao.house", fromlist=["ITEMS"]).ITEMS}, key=len, reverse=True):
            if str(label).lower() in text:
                return {"action": "go_to_object", "args": {"name": label}}
        return {"action": "preview", "args": {"instruction": instruction}}


class PlanningAgent:
    def prepare(self, instruction, perception, memory, navigation=None):
        text = str(instruction or "").strip()
        return {
            "instruction": text,
            "memory_context": memory,
            "visible_context": perception,
            "recommended_next_step": navigation,
        }


class MemoryAgent:
    def recall(self, session, instruction):
        try:
            return session.task_memory(instruction=instruction)
        except Exception as e:
            return {"enabled": False, "error": f"{type(e).__name__}: {e}"}


class SafetyAgent:
    def authorize(self, session, action):
        try:
            return {
                "decision": "AUTHORIZE" if not session.stopped and not session._pose()["fallen"] else "REJECT",
                "action": action,
                "deterministic_guard_required": True,
            }
        except Exception as e:
            return {"decision": "REJECT", "action": action, "reason": f"{type(e).__name__}: {e}"}


class EvaluationAgent:
    def summarize(self, session, result=None):
        try:
            pose = session._pose()
        except Exception:
            pose = None
        return {
            "result": result,
            "pose": pose,
            "metrics": session.accuracy_report(),
            "stopped": getattr(session, "stopped", None),
        }


class MultiAgentCoordinator:
    """Coordinates specialists and optionally executes one guarded recommendation."""

    def __init__(self, session):
        self.session = session
        self.perception = PerceptionAgent()
        self.navigation = NavigationAgent()
        self.planning = PlanningAgent()
        self.memory = MemoryAgent()
        self.safety = SafetyAgent()
        self.evaluation = EvaluationAgent()

    def coordinate(self, instruction, execute=False):
        perception = self.perception.observe(self.session)
        memory = self.memory.recall(self.session, instruction)
        navigation = self.navigation.recommend(self.session, instruction)
        planned = self.planning.prepare(instruction, perception, memory, navigation)
        safety = self.safety.authorize(self.session, navigation)
        preview = {"instruction": instruction, "perception": perception,
                   "memory": memory, "navigation": navigation, "plan": planned, "safety": safety}
        if execute:
            if safety["decision"] != "AUTHORIZE":
                preview["execution"] = {"status": "rejected", "message": "specialist safety gate rejected the action"}
            else:
                from orbit_ros.nao.humanoid import HUMANOID_TOOLS
                tool = navigation.get("action")
                if tool not in HUMANOID_TOOLS:
                    result = {"status": "rejected", "message": "no executable recommendation was produced"}
                else:
                    result = self.session.robot_call(tool, navigation.get("args", {}))
                preview["execution"] = {
                    "status": result.get("status"),
                    "result": result,
                    "safety_guard": "deterministic HumanoidGuard remains authoritative",
                }
        return {"status": "ok", "execute_requested": bool(execute), "agents": preview}
