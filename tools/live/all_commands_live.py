"""Live MCP command checks against the real Webots NAO (port 1235).

Every command is invoked through the REAL dispatch path HumanoidMcpServer.call_tool(name, args) on a live
HumanoidSession(sim="webots") extern controller. Results include attempted and missing tools, errors and selected
live pose/state checks. An attempted call is not proof of success. No mocks, no fake sim.

Usage (Webots house already open on 1235):
    python tools/live/all_commands_live.py

Writes results_live/allcmds_<ts>/results.json (one entry per command) + trace.jsonl.
"""
import json, math, os, sys, time
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
from orbit_ros.nao.humanoid import HumanoidSession, HUMANOID_TOOLS
from orbit_ros.nao.mcp_server import HumanoidMcpServer, H_SESSION_TOOLS

OUT = os.path.join("results_live", "allcmds_" + time.strftime("%Y%m%dT%H%M%SZ", time.gmtime()))
RESULTS = []
_trace = None


def call(srv, name, args):
    """Invoke through the real MCP dispatch; normalize (payload, is_error)."""
    try:
        r = srv.call_tool(name, args or {})
        if isinstance(r, tuple):
            payload, is_err = r[0], bool(r[1])
        else:
            payload, is_err = r, False
        return {"ok_call": True, "is_error": is_err, "payload": payload}
    except Exception as e:
        return {"ok_call": False, "is_error": True, "error": f"{type(e).__name__}: {e}"}


def record(name, kind, args, res, note=""):
    status = None
    p = res.get("payload")
    if isinstance(p, dict):
        status = p.get("status")
    row = {"command": name, "kind": kind, "args": args, "call_ok": res.get("ok_call"),
           "is_error": res.get("is_error"), "status": status, "note": note,
           "error": res.get("error"), "payload_head": _head(p)}
    _trace.write(json.dumps(row, default=str) + "\n"); _trace.flush()
    RESULTS.append(row)
    print(f"[{kind:7}] {name:18} args={json.dumps(args,default=str)[:40]:42} -> status={status} is_error={res.get('is_error')} {note}")


def _head(p):
    try:
        s = json.dumps(p, default=str)
    except Exception:
        s = str(p)
    return s[:300]


def pose(s):
    return dict(s._pose())


def cancel_and_wait(srv, task_id):
    cancelled = call(srv, "cancel_task", {})
    record("cancel_task", "valid", {}, cancelled)
    if (not cancelled["ok_call"] or cancelled["is_error"] or not isinstance(cancelled["payload"], dict)
            or cancelled["payload"].get("status") not in ("ok", "cancel_requested")):
        raise RuntimeError("asynchronous cancellation failed; no further motions will be attempted")
    deadline = time.monotonic() + 120
    while True:
        task = call(srv, "get_task_status", {"task_id": task_id})
        if not task["ok_call"] or task["is_error"] or not isinstance(task["payload"], dict):
            record("get_task_status", "valid", {"task_id": task_id}, task)
            raise RuntimeError("asynchronous task state is unknown; no further motions will be attempted")
        status = task["payload"].get("status")
        if status in ("cancelled", "succeeded", "failed"):
            record("get_task_status", "valid", {"task_id": task_id}, task)
            return
        if status not in ("queued", "running", "cancel_requested"):
            record("get_task_status", "valid", {"task_id": task_id}, task)
            raise RuntimeError(f"unexpected asynchronous task state {status!r}; no further motions will be attempted")
        if time.monotonic() >= deadline:
            record("get_task_status", "valid", {"task_id": task_id}, task)
            raise TimeoutError("asynchronous task did not stop after cancellation")
        time.sleep(0.25)


def main():
    global _trace
    os.makedirs(OUT, exist_ok=True)
    _trace = open(os.path.join(OUT, "trace.jsonl"), "w", encoding="utf-8")
    s = HumanoidSession(sim="webots")
    srv = HumanoidMcpServer(s, "allcmds")
    # scene start (resets stop-latch / start pose) — also the first command under test
    scene = call(srv, "load_scene", {"scene": "living_room"})
    record("load_scene", "valid", {"scene": "living_room"}, scene, "scene start")
    if (not scene["ok_call"] or scene["is_error"] or not isinstance(scene["payload"], dict)
            or scene["payload"].get("scene") != "living_room" or scene["payload"].get("simulator") != "webots"):
        raise RuntimeError("live scene initialization failed; no further commands will be attempted")
    connection = call(srv, "connection_status", {})
    record("connection_status", "valid", {}, connection, "live controller preflight")
    if (not connection["ok_call"] or connection["is_error"] or not isinstance(connection["payload"], dict)
            or not connection["payload"].get("connected") or not connection["payload"].get("ready")
            or connection["payload"].get("fallen")):
        raise RuntimeError("live controller is not ready; no further commands will be attempted")

    before_clarification = pose(s)
    motions_before_clarification = s.motions
    for name, args in (
        ("preview_task", {"instruction": "go to the room"}),
        ("plan_and_execute", {"instruction": "go to the room"}),
        ("start_task", {"tool": "plan_and_execute", "arguments": {"instruction": "go to the room"}}),
    ):
        result = call(srv, name, args)
        record(name, "verify", args, result, "unspecified room must ask without motion")
        if (not result["ok_call"] or result["is_error"] or not isinstance(result["payload"], dict)
                or result["payload"].get("status") != "deferred"
                or "Which room" not in result["payload"].get("message", "")):
            raise RuntimeError(f"{name} did not request room clarification; stopping live checks")
    after_clarification = pose(s)
    if s.motions != motions_before_clarification or _d(before_clarification, after_clarification) > 0.02:
        raise RuntimeError("robot moved during room clarification; stopping live checks")

    record("load_scene", "invalid", {"scene": "narnia"}, call(srv, "load_scene", {"scene": "narnia"}), "unknown scene")

    # ---------- read-only / status tools (safe, no motion) ----------
    for name in ["get_pose", "get_status", "house_info", "get_map", "list_scenes", "get_capabilities",
                 "connection_status", "system_diagnostics", "debug_view", "describe_view", "look_around", "scan_obstacles",
                 "motion_accuracy", "motion_stop_status", "clean_status", "verify_cleaning", "verify_task", "recall_memory",
                 "get_robot_health", "robot_diagnostics", "relocalize_robot", "get_scene_graph", "speak_status"]:
        record(name, "valid", {}, call(srv, name, {}), "read-only")
    record("mark_landmark", "valid", {"name": "live_command_test"}, call(srv, "mark_landmark", {"name": "live_command_test"}))
    record("coordinate_agents", "valid", {"instruction": "go to the kitchen", "execute": False},
           call(srv, "coordinate_agents", {"instruction": "go to the kitchen", "execute": False}), "advisory only")
    record("create_experiment_manifest", "valid", {"manifest": {"name": "live-command-test", "scenario": {"sim": "webots"}}},
           call(srv, "create_experiment_manifest", {"manifest": {"name": "live-command-test", "scenario": {"sim": "webots"}}}))
    record("benchmark_compare", "valid", {"paths": []}, call(srv, "benchmark_compare", {"paths": []}), "empty comparison")
    evidence = {"feature": "live-command-test", "tested_at": None, "webots": "unknown", "world": "orbit_house",
                "mcp_tool": "validate_evidence", "initial_pose": None, "final_pose": None,
                "status": "NOT TESTED", "result": None, "evidence_paths": []}
    record("validate_evidence", "valid", {"record": evidence}, call(srv, "validate_evidence", {"record": evidence}))
    for name in ("capture_evidence", "export_session_report", "task_certificate", "spatial_evidence", "replay_export"):
        record(name, "valid", {}, call(srv, name, {}), "evidence output")
    record("recall_memory", "invalid", {"limit": 999}, call(srv, "recall_memory", {"limit": 999}), "out-of-range limit")
    record("task_memory", "valid", {"instruction": "go to the kitchen"}, call(srv, "task_memory", {"instruction": "go to the kitchen"}))
    record("look", "valid", {}, call(srv, "look", {}), "camera frame (webots)")
    record("camera", "valid", {"mode": "overview"}, call(srv, "camera", {"mode": "overview"}), "viewpoint render")
    record("camera", "invalid", {"mode": "bogus"}, call(srv, "camera", {"mode": "bogus"}), "bad mode")

    # ---------- effector / gesture (no travel) ----------
    record("wave", "valid", {}, call(srv, "wave", {}))
    record("greet", "valid", {}, call(srv, "greet", {}))

    # ---------- small motions with invalid inputs (range/enum) ----------
    record("walk_forward", "invalid", {"steps": 99}, call(srv, "walk_forward", {"steps": 99}), "range>6")
    record("walk_backward", "invalid", {"steps": 0}, call(srv, "walk_backward", {"steps": 0}), "range<1")
    record("turn", "invalid", {"direction": "left", "degrees": 33}, call(srv, "turn", {"direction": "left", "degrees": 33}), "bad degrees")
    record("side_step", "invalid", {"direction": "up"}, call(srv, "side_step", {"direction": "up"}), "bad direction")
    record("go_to_room", "invalid", {"room": "garage"}, call(srv, "go_to_room", {"room": "garage"}), "unknown room")
    record("go_to_object", "invalid", {"name": "spaceship"}, call(srv, "go_to_object", {"name": "spaceship"}), "unknown object")
    record("turn_to_object", "invalid", {"name": "spaceship"}, call(srv, "turn_to_object", {"name": "spaceship"}), "unknown object")
    record("go_to", "invalid", {"x": 20, "y": 3}, call(srv, "go_to", {"x": 20, "y": 3}), "outside house")
    record("clean", "invalid", {"mode": "polish"}, call(srv, "clean", {"mode": "polish"}), "bad mode")
    record("clean_direction", "invalid", {"direction": "nowhere"}, call(srv, "clean_direction", {"direction": "nowhere"}), "bad direction")

    # ---------- small motions VALID + true-pose verification ----------
    p0 = pose(s)
    walk = call(srv, "walk_forward", {"steps": 1})
    record("walk_forward", "valid", {"steps": 1}, walk, f"from {_xy(p0)}")
    p1 = pose(s); record("walk_forward", "verify", {}, {"ok_call": True, "is_error": not _moved_or_guarded(p0, p1, walk), "payload": {"status": "moved_or_guarded"}}, f"to {_xy(p1)} d={_d(p0,p1)}")
    record("turn", "valid", {"direction": "left", "degrees": 40}, call(srv, "turn", {"direction": "left", "degrees": 40}))
    record("side_step", "valid", {"direction": "right"}, call(srv, "side_step", {"direction": "right"}))
    record("walk_backward", "valid", {"steps": 1}, call(srv, "walk_backward", {"steps": 1}))

    # ---------- navigation VALID + true-pose verification (state-changing) ----------
    r = call(srv, "go_to_room", {"room": "kitchen"}); pk = pose(s)
    record("go_to_room", "valid", {"room": "kitchen"}, r, f"room={pk.get('room')} {_xy(pk)}")
    record("go_to_room", "verify", {}, {"ok_call": True, "is_error": pk.get("room") != "kitchen", "payload": {"room": pk.get("room")}}, "true pose in kitchen")
    r = call(srv, "go_to_object", {"name": "fridge"}); pf = pose(s)
    record("go_to_object", "valid", {"name": "fridge"}, r, f"{_xy(pf)}")
    record("search_visible_object", "valid", {"name": "fridge"}, call(srv, "search_visible_object", {"name": "fridge"}))
    record("wait_for_object", "valid", {"name": "fridge", "timeout_seconds": 1},
           call(srv, "wait_for_object", {"name": "fridge", "timeout_seconds": 1}))
    record("turn_to_object", "valid", {"name": "sink"}, call(srv, "turn_to_object", {"name": "sink"}), "face in place")
    record("follow_object", "valid", {"name": "fridge", "seconds": 60},
           call(srv, "follow_object", {"name": "fridge", "seconds": 60}))
    record("look_at_point", "valid", {"x": 4.8, "y": 3.1}, call(srv, "look_at_point", {"x": 4.8, "y": 3.1}))
    record("room_snapshot", "valid", {"room": "kitchen"}, call(srv, "room_snapshot", {"room": "kitchen"}))
    record("patrol_rooms", "valid", {"rooms": "kitchen", "stop_at_start": True},
           call(srv, "patrol_rooms", {"rooms": "kitchen", "stop_at_start": True}))
    record("safe_patrol", "valid", {"rooms": ["kitchen"], "rounds": 1},
           call(srv, "safe_patrol", {"rooms": ["kitchen"], "rounds": 1}))
    record("safe_home", "valid", {}, call(srv, "safe_home", {}))
    r = call(srv, "go_to", {"x": 4.8, "y": 3.1}); pg = pose(s)
    record("go_to", "valid", {"x": 4.8, "y": 3.1}, r, f"{_xy(pg)}")
    record("join_tv_watching", "valid", {}, call(srv, "join_tv_watching", {}), "beside sofa facing TV")

    # ---------- cleaning (state-changing) ----------
    record("clean", "valid", {"mode": "vacuum"}, call(srv, "clean", {"mode": "vacuum"}), "pass at current spot")
    record("clean_direction", "valid", {"direction": "forward", "steps": 1, "mode": "vacuum"}, call(srv, "clean_direction", {"direction": "forward", "steps": 1, "mode": "vacuum"}))
    record("pause_cleaning", "valid", {}, call(srv, "pause_cleaning", {}))
    record("resume_cleaning", "valid", {}, call(srv, "resume_cleaning", {}))
    record("clean_corners", "valid", {"room": "kitchen", "mode": "vacuum"}, call(srv, "clean_corners", {"room": "kitchen", "mode": "vacuum"}), "one room corners")
    record("clean_room", "valid", {"room": "kitchen", "pattern": "quick", "mode": "vacuum"}, call(srv, "clean_room", {"room": "kitchen", "pattern": "quick", "mode": "vacuum"}), "quick sweep")

    # ---------- planning macros ----------
    record("plan_tasks", "valid", {"steps": [{"room": "bedroom"}, {"room": "kitchen"}]}, call(srv, "plan_tasks", {"steps": [{"room": "bedroom"}, {"room": "kitchen"}]}), "plan only, no motion")
    record("plan_tasks", "invalid", {"steps": []}, call(srv, "plan_tasks", {"steps": []}), "empty steps")
    record("run_plan", "valid", {"steps": [{"room": "bedroom"}], "finish": "stay"}, call(srv, "run_plan", {"steps": [{"room": "bedroom"}], "finish": "stay"}), "1-step run")
    record("return_to_start", "valid", {}, call(srv, "return_to_start", {}), "walk back to start")
    # tour_house: bounded; finish stay to limit time
    record("tour_house", "valid", {"finish": "stay"}, call(srv, "tour_house", {"finish": "stay"}), "visit each room")
    # clean_house: the longest; run it last among motions
    record("clean_house", "valid", {"pattern": "quick", "mode": "vacuum"}, call(srv, "clean_house", {"pattern": "quick", "mode": "vacuum"}), "whole-house quick sweep")

    # ---------- MetaTool tools ----------
    good_plan = {"goal": "go to the kitchen", "feasible": True, "steps": [{"id": "s1", "tool": "go_to_room", "args": {"room": "kitchen"}}]}
    bad_plan = {"goal": "x", "feasible": True, "steps": [{"id": "s1", "tool": "teleport", "args": {}}]}
    record("validate_plan", "valid", {"plan": good_plan}, call(srv, "validate_plan", {"plan": good_plan}), "admissible")
    record("validate_plan", "invalid", {"plan": bad_plan}, call(srv, "validate_plan", {"plan": bad_plan}), "UNKNOWN_TOOL")
    record("preview_task", "valid", {"instruction": "go to the kitchen"}, call(srv, "preview_task", {"instruction": "go to the kitchen"}), "read-only preview")
    record("execute_plan", "valid", {"plan": good_plan}, call(srv, "execute_plan", {"plan": good_plan}), "guarded execution")
    record("execute_plan", "invalid", {"plan": bad_plan}, call(srv, "execute_plan", {"plan": bad_plan}), "rejected, no motion")
    record("plan_and_execute", "valid", {"instruction": "go to the bedroom"}, call(srv, "plan_and_execute", {"instruction": "go to the bedroom"}), "real provider plan+exec")
    record("plan_and_execute", "invalid", {"instruction": "fly to the moon"}, call(srv, "plan_and_execute", {"instruction": "fly to the moon"}), "infeasible -> refuse")

    # ---------- asynchronous task and cancellation ----------
    started = call(srv, "start_task", {"tool": "wave", "arguments": {}})
    record("start_task", "valid", {"tool": "wave", "arguments": {}}, started)
    if (not started["ok_call"] or started["is_error"] or not isinstance(started["payload"], dict)
            or started["payload"].get("status") != "accepted" or not started["payload"].get("task_id")):
        raise RuntimeError("asynchronous task start was not confirmed; no further motions will be attempted")
    cancel_and_wait(srv, started["payload"]["task_id"])
    record("resume_task", "valid", {}, call(srv, "resume_task", {}))

    # ---------- no-go zone + stop-latch + recovery (safety) ----------
    record("set_no_go_zone", "valid", {"x": 4.2, "y": 3.1, "radius": 0.3}, call(srv, "set_no_go_zone", {"x": 4.2, "y": 3.1, "radius": 0.3}))
    record("set_no_go_zone", "invalid", {"x": "a", "y": 3.1}, call(srv, "set_no_go_zone", {"x": "a", "y": 3.1}), "bad x type")
    record("stand_up", "valid", {}, call(srv, "stand_up", {}), "recover posture")
    # stop_robot LAST among motions: it latches until load_scene
    stop = call(srv, "stop_robot", {})
    record("stop_robot", "valid", {}, stop, "engage stop-latch")
    r_after = call(srv, "wave", {})
    record("stop_robot", "verify", {}, {"ok_call": True, "is_error": not _stopped_motion_refused(stop, r_after),
                                       "payload": {"motion_after_stop": r_after.get("payload")}}, "motion refused after stop")
    # reset the latch for cleanliness
    record("load_scene", "reset", {"scene": "living_room"}, call(srv, "load_scene", {"scene": "living_room"}), "clear stop-latch")
    record("human_await", "valid", {"timeout_seconds": 1}, call(srv, "human_await", {"timeout_seconds": 1}))
    record("load_scene", "reset", {"scene": "living_room"}, call(srv, "load_scene", {"scene": "living_room"}), "clear human-wait latch")

    # ---------- internet-dependent ----------
    record("search_github", "valid", {"query": "nao humanoid robot language:python", "limit": 3}, call(srv, "search_github", {"query": "nao humanoid robot language:python", "limit": 3}), "needs internet")
    record("search_github", "invalid", {"query": ""}, call(srv, "search_github", {"query": ""}), "empty query")
    record("search_arxiv", "valid", {"query": "humanoid robot navigation", "limit": 3}, call(srv, "search_arxiv", {"query": "humanoid robot navigation", "limit": 3}), "needs internet")
    record("search_crossref", "valid", {"query": "humanoid robot navigation", "limit": 3}, call(srv, "search_crossref", {"query": "humanoid robot navigation", "limit": 3}), "needs internet")
    record("generate_research_report", "valid", {"title": "ORBIT Live Research Report", "sections": {"Summary": "Live test report"}}, call(srv, "generate_research_report", {"title": "ORBIT Live Research Report", "sections": {"Summary": "Live test report"}}), "local report")

    _finish()


def _xy(p):
    return f"({round(p.get('x',0),2)},{round(p.get('y',0),2)})" if p else "(?)"


def _d(a, b):
    if not a or not b:
        return "?"
    return round(math.hypot(b.get("x", 0) - a.get("x", 0), b.get("y", 0) - a.get("y", 0)), 3)


def _moved_or_guarded(a, b, result):
    payload = result.get("payload")
    if isinstance(payload, dict) and payload.get("status") == "vetoed":
        return True
    if not result.get("ok_call") or result.get("is_error") or not a or not b:
        return False
    return math.hypot(b["x"] - a["x"], b["y"] - a["y"]) > 0.01


def _stopped_motion_refused(stop, motion):
    stop_payload = stop.get("payload")
    motion_payload = motion.get("payload")
    return (stop.get("ok_call") and not stop.get("is_error") and isinstance(stop_payload, dict)
            and stop_payload.get("status") == "ok" and motion.get("ok_call") and motion.get("is_error")
            and isinstance(motion_payload, dict) and motion_payload.get("status") == "rejected"
            and "robot is stopped" in motion_payload.get("message", ""))


def _finish():
    _trace.close()
    # coverage check: every registered tool must appear at least once
    allnames = set(HUMANOID_TOOLS) | set(H_SESSION_TOOLS)
    tested = {r["command"] for r in RESULTS}
    missing = sorted(allnames - tested)
    successful = {r["command"] for r in RESULTS
                  if r["kind"] == "valid" and r["call_ok"] and not r["is_error"]
                  and (r["command"] == "get_task_status" or
                       r["status"] not in ("failed", "error", "rejected", "vetoed", "cancelled"))}
    summary = {
        "total_commands": len(allnames),
        "commands_tested": len(tested & allnames),
        "commands_with_successful_valid_call": len(successful & allnames),
        "without_successful_valid_call": sorted(allnames - successful),
        "missing": missing,
        "valid_calls": sum(1 for r in RESULTS if r["kind"] == "valid"),
        "invalid_calls": sum(1 for r in RESULTS if r["kind"] == "invalid"),
        "verify_checks": sum(1 for r in RESULTS if r["kind"] == "verify"),
        "call_failures_exceptions": [r["command"] for r in RESULTS if not r["call_ok"]],
    }
    with open(os.path.join(OUT, "results.json"), "w", encoding="utf-8") as f:
        json.dump({"summary": summary, "results": RESULTS}, f, indent=1, default=str)
    print("\n==== COVERAGE ====")
    print(json.dumps(summary, indent=1))
    print("EVIDENCE:", OUT)


if __name__ == "__main__":
    from orbit_mcp_server import _WebotsControllerLock
    lock = _WebotsControllerLock().acquire()
    try:
        main()
    finally:
        try:
            if _trace is not None and not _trace.closed:
                _finish()
        finally:
            lock.release()
