"""The deterministic meta-tool executor (section 4.8).

MetaToolAgent(session, registry, llm, memory, config).run(instruction) -> RunResult:
  1. plan with the schema, validate, self-refine (<=3 rounds) BEFORE any motion;
  2. refusal (feasible:false) -> say the reason, 0 motions;
  3. execute in topological order, NO LLM between steps; per step: resolve ${refs} -> precondition -> loop guard ->
     session.robot_call (unchanged validation+guard+motion) -> verifier;
  4. on failure: skip | abort | repair (plan the remaining work only, validate with done_ids, splice);
  5. reflex: after a fall the only non-plan action is the real stand_up (Phase 1);
  6. steps whose deps failed are skipped;
  7. success = every non-skipped step done AND verified.
  8. execution memory: a persistent scratchpad (scratchpad.py) holds the plan, every step's observation and every replan;
     the planner sees it on repair, and it survives the run on disk;
  9. controlled replanning: after each completed step the REMAINING steps are re-checked against the live facts; when an
     observation invalidates them, the remaining work is replanned before a doomed step runs (bounded by the repair
     budget). A repair plan that changes the goal (instruction drift) is rejected;
 10. a read-only (sensing) call repeated with the same arguments in an unchanged state reuses the earlier observation
     instead of calling the robot again.

Nothing here bypasses session.robot_call. The guard never sees memory or LLM output."""
from __future__ import annotations
import json, os, time
from dataclasses import dataclass, field

from . import spec as mspec
from . import prompts
from .plan import Plan, resolve_refs
from .validator import validate
from .guard import LoopGuard, Budget
from .trace import Trace


@dataclass
class Config:
    max_refine: int = 3
    budget: Budget = field(default_factory=Budget)
    use_memory: bool = True
    allow_repair: bool = True
    # Phase 17 switches (all preserve the safety pipeline; none bypass robot_call/guard):
    check_complete: bool = False      # feature 1: drive bounded refinement on INCOMPLETE goal targets
    planning_mode: str = "single_constrained"   # feature 1: single_constrained | two_pass | single_free
    use_tool_retrieval: bool = False  # feature 8: plan with a retrieved tool subset (validator keeps full catalogue)
    retrieval_k: int = 12
    use_safety_gate: bool = False     # feature 3: deterministic AUTHORIZE/DEFER/REJECT gate + task contract
    vote_k: int = 1                   # feature 5: >1 enables consistency voting over normalized goals
    # Execution memory + plan conditioning (on by default: none of them can move the robot by themselves):
    scratchpad_path: str = None       # None: next to the session log (results_mcp/scratchpad_latest.json); "" disables
    reuse_readonly: bool = True       # reuse an identical sensing call's observation while the state is unchanged
    replan_on_observation: bool = True  # re-check the remaining plan after every step; replan when it no longer holds
    drift_guard: bool = True          # reject a repair plan whose goal (verb/targets) differs from the original


@dataclass
class RunResult:
    success: bool
    status: str                      # done | refused | failed | aborted | invalid_plan
    plan: dict
    steps: list
    said: list
    metrics: dict
    certificate: dict = None


class MetaToolAgent:
    def __init__(self, session, registry, llm=None, memory=None, config=None, trace_path=None, hud=None):
        self.s = session
        self.registry = registry
        self.llm = llm
        self.memory = memory if memory is not None else getattr(session, "memory", None)
        self.cfg = config or Config()
        self.tr = Trace(trace_path, live=getattr(session, "sim", None) == "webots")
        self.guard = LoopGuard(budget=self.cfg.budget)
        self.said = []
        self.hud = hud or (lambda **k: None)
        self._repairs = 0
        self._contract = None
        self.pad = None
        self._readonly_cache = {}                     # (tool, args, state digest) -> result
        self._goal_key = None
        self.counters = {"reused_calls": 0, "observation_replans": 0, "drift_rejected": 0}

    def _scratchpad_path(self):
        if self.cfg.scratchpad_path == "":
            return None
        if self.cfg.scratchpad_path:
            return self.cfg.scratchpad_path
        log = getattr(self.s, "log_path", None)
        return os.path.join(os.path.dirname(log), "scratchpad_latest.json") if log else None

    def _open_pad(self, instruction):
        if self.pad is None:
            from .scratchpad import Scratchpad
            self.pad = Scratchpad(self._scratchpad_path(), instruction)
        return self.pad

    # ---- public ----
    def preview(self, instruction) -> dict:
        """Create and map-check a plan without executing it or writing task memory."""
        self.tr.event("preview_start", instruction=instruction)
        try:
            plan = self._plan(instruction)
            if plan is None:
                result = {"status": "error", "ready": False, "moved": False,
                          "message": "no valid plan could be produced"}
            elif not plan.feasible:
                result = {"status": "refused", "ready": False, "moved": False,
                          "message": plan.refusal_reason or "the request was refused",
                          "preview_status": "refused", "plan": plan.to_dict()}
            else:
                issues = validate(plan, self.registry, mspec.facts(self.s), check_complete=self.cfg.check_complete)
                if issues:
                    result = {"status": "invalid_plan", "ready": False, "moved": False,
                              "preview_status": "invalid_plan",
                              "issues": [i.as_dict() for i in issues], "plan": plan.to_dict()}
                else:
                    from .dryrun import preview_plan
                    result = preview_plan(self.s, plan)
                    result["plan"] = plan.to_dict()
            self.tr.event("preview_done", status=result["status"], ready=result.get("ready", False), moved=False)
            return result
        finally:
            self.tr.close()

    def run(self, instruction) -> RunResult:
        self.tr.event("start", instruction=instruction)
        self._capture_event("04_Task_Execution", instruction, label="start")
        self._open_pad(instruction)
        plan = self._plan(instruction)
        if plan is None:
            return self._finish(Plan(goal=instruction, feasible=False, refusal_reason="no valid plan could be produced"),
                                "invalid_plan", False)
        if not plan.feasible:
            self._say(plan.refusal_reason or "I cannot do that safely.")
            self.tr.event("rejected", reason=plan.refusal_reason)
            return self._finish(plan, "refused", False)
        # Feature 3: deterministic safety gate. Final AUTHORIZE/DEFER/REJECT is by code rules, not the LLM.
        if self.cfg.use_safety_gate:
            gate = self._safety_gate(instruction, plan)
            self.tr.event("safety_gate", **gate.as_dict())
            if gate.decision == "REJECT":
                self._say(gate.reason or "I cannot do that safely.")
                plan.feasible = False; plan.refusal_reason = gate.reason
                return self._finish(plan, "refused", False)
            if gate.decision == "DEFER":
                self._say(gate.question or gate.reason or "I need more information before I can act.")
                plan.feasible = False; plan.refusal_reason = "deferred: " + (gate.reason or "")
                return self._finish(plan, "deferred", False)
            self._contract = gate.contract      # monitored during execution; never overrides the guard
        return self._execute(plan, instruction)

    def _safety_gate(self, instruction, plan):
        from . import safety_gate as sg
        facts = mspec.facts(self.s)
        known = [f[len("known("):-1] for f in facts if f.startswith("known(")]
        # person sensing is NOT wired into the live metatool path -> report False (gate will DEFER if a person is implicated)
        return sg.evaluate(instruction, goal_struct=plan.goal_struct, plan=plan, facts=facts,
                           known_names=known, person_sensing=False)

    # ---- planning + refine (no motion) ----
    def _plan(self, instruction):
        from .schema import plan_json_schema
        facts = mspec.facts(self.s)
        # Feature 8: tool retrieval. The planner sees a retrieved SUBSET; the validator always uses the full
        # registry (self.registry). On a retrieval miss we retry ONCE with the full catalogue and record it.
        if self.cfg.use_tool_retrieval:
            from . import tool_retrieval as tret
            names = tret.retrieve(instruction, self.registry, k=self.cfg.retrieval_k)
            plan_registry = tret.subset_registry(self.registry, names)
            self.tr.event("retrieval", k=self.cfg.retrieval_k, chosen=names)
            plan = self._plan_voted(instruction, facts, plan_registry)
            if plan is not None and plan.feasible and tret.retrieval_miss(plan, names):
                self.tr.event("retrieval", miss=True, note="plan needs a tool outside the subset; retrying full catalogue")
                plan = self._plan_voted(instruction, facts, self.registry)
            return plan
        return self._plan_voted(instruction, facts, self.registry)

    def _plan_voted(self, instruction, facts, plan_registry):
        """Feature 5: when vote_k>1, generate K candidate plans and carry forward the winning (most-agreed) one.
        The winner still passes full validation downstream. vote_k<=1 is the normal single-plan path."""
        k = max(1, int(self.cfg.vote_k))
        if k <= 1:
            return self._plan_once(instruction, facts, plan_registry)
        from . import voting
        cands = []
        for i in range(k):
            p = self._plan_once(instruction, facts, plan_registry)
            if p is not None:
                cands.append(p)
        if not cands:
            return None
        winner, tally = voting.vote(cands)
        self.tr.event("vote", k=k, candidates=len(cands), tally=tally, agreement=voting.agreement(cands))
        return winner

    def _plan_once(self, instruction, facts, plan_registry):
        """Generate + bounded-refine a plan. plan_registry is what the PLANNER sees; validation uses self.registry."""
        from .schema import plan_json_schema
        schema = plan_json_schema(plan_registry, strict=True)
        state = self._state()
        brief = self._memory_brief(instruction) if self.cfg.use_memory else ""
        sys = prompts.system_prompt(plan_registry)
        scene = self._scene_brief()
        usr = prompts.user_prompt(instruction, state, brief, facts, scene_brief=scene)
        messages = [{"role": "system", "content": sys}, {"role": "user", "content": usr}]
        if self.llm is None or not self.llm.available():
            self.tr.event("llm", error="no provider available"); return None
        d, raw, mode = self.llm.plan(messages, schema)
        self.tr.event("llm", mode=mode, got_json=d is not None)
        if d is None: return None
        plan = Plan.from_dict(d)
        for rnd in range(self.cfg.max_refine):
            issues = validate(plan, self.registry, facts, check_complete=self.cfg.check_complete)
            self.tr.event("validate", round=rnd, issues=[i.as_dict() for i in issues])
            if not issues: break
            messages.append({"role": "assistant", "content": raw})
            messages.append({"role": "user", "content": prompts.refine_prompt(issues)})
            d, raw, mode = self.llm.plan(messages, schema)
            self.tr.event("llm", mode=mode, got_json=d is not None, refine=rnd + 1)
            if d is None: return None
            plan = Plan.from_dict(d)
        issues = validate(plan, self.registry, facts, check_complete=self.cfg.check_complete)
        if issues:
            self.tr.event("rejected", reason="plan still invalid after refine", issues=[i.as_dict() for i in issues])
            # a still-invalid plan is refused rather than executed
            plan.feasible = False
            plan.refusal_reason = "could not form a valid plan: " + "; ".join(i.msg for i in issues[:3])
        self.tr.event("plan", plan=plan.to_dict())
        self._capture_event("04_Task_Execution", instruction, tool="plan",
                            result=plan.to_dict(), label="plan")
        return plan

    # ---- execution ----
    def resume(self, snapshot) -> RunResult:
        """Continue a cancelled or interrupted plan (scratchpad.resumable()). Steps already done are not repeated;
        the step that was stopped runs again from the start. Before anything moves, the remaining steps are
        re-checked against the live state; when they no longer hold, the plan is repaired (if a planner is
        available) or the resume is refused, never run blind."""
        plan = Plan.from_dict(snapshot.get("plan") or {}, keep_progress=True)
        instruction = snapshot.get("instruction") or plan.goal
        self.tr.event("resume", instruction=instruction,
                      done=[st.id for st in plan.steps if st.status == "done"],
                      remaining=[st.id for st in plan.steps if st.status not in ("done", "skipped")])
        self._open_pad(instruction)
        done_ids = [st.id for st in plan.steps if st.status in ("done", "skipped")]
        issues = validate(plan, self.registry, mspec.facts(self.s), done_ids=done_ids)
        if issues:
            nxt = next((st for st in plan.steps if st.status not in ("done", "skipped")), None)
            spliced = None
            if nxt is not None and self.cfg.allow_repair and self.llm is not None and self.llm.available():
                nxt.result = {"status": "invalidated", "message": "not resumed: " + "; ".join(i.msg for i in issues[:3])}
                spliced = self._repair(plan, nxt, instruction, kind="observation")
            if spliced is None:
                self.tr.event("rejected", reason="resume: remaining plan no longer valid",
                              issues=[i.as_dict() for i in issues])
                return self._finish(plan, "invalid_plan", False)
            plan = spliced
        return self._execute(plan, instruction, results=dict(snapshot.get("results") or {}))

    def _cancelled(self, plan, s=None):
        """The user cancelled (stop latch set): end the run as 'cancelled' and keep it resumable. No repair is
        attempted, since every motion is refused until the latch is cleared."""
        if s is not None:
            s.status = "pending"                         # its effect is incomplete: a resume runs it again
            if self.pad is not None: self.pad.mark(s)
        self.tr.event("cancelled", step=getattr(s, "id", None))
        return self._finish(plan, "cancelled", False)

    def _execute(self, plan, instruction, results=None):
        results = results if results is not None else {}   # step_id -> result dict (for ${refs})
        pad = self._open_pad(instruction)
        pad.set_plan(plan)
        from .voting import plan_key
        self._goal_key = plan_key(plan)
        self._goal_struct = dict(plan.goal_struct or {})
        self._goal_steps = [{"args": dict(st.args or {})} for st in plan.steps]   # they name the destination (#143)
        try:
            order = plan.topo_order()
        except ValueError as e:
            self.tr.event("rejected", reason=str(e)); return self._finish(plan, "invalid_plan", False)
        # The time budget limits execution, not waiting: it starts here (after planning) and excludes time slept on
        # provider rate limits (live 2026-12-05: two 429 waits of ~8 min during planning used up the 900 s budget,
        # and the first step was aborted before it ran).
        self._exec_t0, self._wait0 = time.time(), self._llm_wait()
        i = 0
        while i < len(order):
            s = order[i]
            if s.status in ("done", "skipped"):            # resumed run: completed steps are never repeated
                i += 1; continue
            if getattr(self.s, "stopped", False):           # cancelled between steps
                return self._cancelled(plan)
            # skip if a dependency failed/skipped
            if any((plan.by_id(a) and plan.by_id(a).status in ("failed", "skipped")) for a in s.after):
                s.status = "skipped"; self.tr.event("tool", step=s.id, tool=s.tool, status="skipped", reason="dependency failed")
                i += 1; continue
            over = self.guard.over_budget(self.tr.counts["llm"], self._repairs, self._exec_elapsed())
            if over:
                self.tr.event("rejected", reason=over); self._abort_reason = over
                return self._finish(plan, "aborted", False)
            outcome = self._run_step(s, plan, results)
            pad.step(s, s.result, reused=bool((s.result or {}).get("_reused")))
            if outcome == "ok":
                i += 1
                invalid = self._remaining_invalid(plan) if self.cfg.replan_on_observation else []
                if invalid:
                    why = "; ".join(x.msg for x in invalid[:3])
                    self.tr.event("observation_invalidates_plan", after_step=s.id, issues=[x.as_dict() for x in invalid])
                    nxt = next((st for st in order[i:] if st.status not in ("done", "skipped")), None)
                    spliced = None
                    if (nxt is not None and self.cfg.allow_repair and self.llm is not None and self.llm.available()
                            and self._repairs < self.cfg.budget.repairs):
                        nxt.result = {"status": "invalidated", "message": f"not run: the live state no longer supports it ({why})"}
                        spliced = self._repair(plan, nxt, instruction, kind="observation")
                    if spliced is not None:
                        self.counters["observation_replans"] += 1
                        plan = spliced
                        try: order = plan.topo_order()
                        except ValueError: return self._finish(plan, "aborted", False)
                        i = next((k for k, st in enumerate(order) if st.status not in ("done", "skipped")), len(order))
                        continue
                    # no replan possible: the step runs and its own live precondition check decides (never a blind run)
                continue
            # failure handling
            if (s.result or {}).get("status") == "cancelled" or getattr(self.s, "stopped", False):
                return self._cancelled(plan, s)
            if s.on_fail == "skip":
                s.status = "skipped"; i += 1; continue
            # "abort" stops the plan after a step that acted and failed. A step REFUSED before anything moved (status
            # rejected: the plan's picture of the world was wrong, e.g. the box is no longer where the plan assumed)
            # is repaired regardless: aborting gains no safety there, and the repaired plan is validated and
            # drift-checked like any other (live plan_repair_20261208T032619Z: the model marked its only step "abort",
            # the box had been moved, and the run aborted with 0 repairs; fix log #105).
            rejected_before_acting = (s.result or {}).get("status") == "rejected"
            if s.on_fail == "abort" and not rejected_before_acting:
                return self._finish(plan, "aborted", False)
            # repair
            if self.cfg.allow_repair and self.llm is not None and self.llm.available() and self._repairs < self.cfg.budget.repairs:
                spliced = self._repair(plan, s, instruction)
                if spliced is not None:
                    plan = spliced
                    try: order = plan.topo_order()
                    except ValueError: return self._finish(plan, "aborted", False)
                    # continue from the first not-done step
                    i = next((k for k, st in enumerate(order) if st.status not in ("done", "skipped")), len(order))
                    continue
            s.status = "failed"
            pad.mark(s)
            return self._finish(plan, "failed", False)
        # success = every non-skipped step done and verified
        ok = all(st.status in ("done", "skipped") for st in plan.steps) and any(st.status == "done" for st in plan.steps)
        return self._finish(plan, "done" if ok else "failed", ok)

    def _run_step(self, s, plan, results):
        s.status = "running"; s.attempts += 1
        self.hud(step=f"{s.id}: {s.tool}")
        try:
            before_pose = self.s._pose()
        except Exception:
            before_pose = None
        # resolve ${refs} from ancestors
        anc = self._ancestors(plan, s.id)
        args, ref_errs = resolve_refs(s.args, results, anc)
        if ref_errs:
            s.status = "failed"; s.result = {"status": "error", "message": "; ".join(ref_errs)}
            self.tr.event("tool", step=s.id, tool=s.tool, status="error", message="; ".join(ref_errs)); return "fail"
        # Feature 11 (fail-closed): the executor may only invoke a REGISTERED tool from the approved plan.
        reg = self.registry if isinstance(self.registry, dict) else {sp.name: sp for sp in self.registry}
        if s.tool not in reg:
            s.status = "failed"; s.result = {"status": "error", "message": f"unregistered tool {s.tool!r} blocked"}
            self.tr.event("tool", step=s.id, tool=s.tool, status="error", message="unregistered tool blocked"); return "fail"
        # live precondition check against current facts
        facts = mspec.facts(self.s); spec = mspec.spec_for(s.tool)
        for req in spec.requires:
            filled = mspec.fill(req, args)
            if filled is None: continue
            neg = filled.startswith("!"); pred = filled[1:] if neg else filled
            holds = pred in facts
            if (neg and holds) or (not neg and not holds):
                s.status = "failed"; s.result = {"status": "rejected", "message": f"precondition {filled} not met"}
                self.tr.event("verify", step=s.id, ok=False, detail=f"precondition {filled}")
                return "fail"
        # a repeated read-only observation in an unchanged state: reuse it (no robot call, no loop-guard strike)
        reuse_key = None
        if self.cfg.reuse_readonly and getattr(reg.get(s.tool), "category", None) == "sensing":
            from .guard import state_digest, _norm_args
            reuse_key = (s.tool, _norm_args(args), state_digest(self.s))
            if reuse_key in self._readonly_cache:
                r = dict(self._readonly_cache[reuse_key]); r["_reused"] = True
                s.result = r; results[s.id] = (r.get("data") or {}) if isinstance(r.get("data"), dict) else {"data": r.get("data")}
                results[s.id].setdefault("status", r.get("status"))
                self.counters["reused_calls"] += 1
                self.tr.event("tool", step=s.id, tool=s.tool, args=args, status=r.get("status"), reused=True)
                ok, detail = spec.verify(args, r, self.s)
                self.tr.event("verify", step=s.id, ok=bool(ok), detail=detail, reused=True)
                s.status = "done" if ok else "failed"
                return "ok" if ok else "fail"
        # loop guard
        allowed, why = self.guard.check(s.tool, args, self.s)
        if not allowed:
            self.tr.event("guard", step=s.id, tool=s.tool, blocked=True, reason=why)
            s.status = "failed"; s.result = {"status": "blocked", "message": why}; return "fail"
        # execute through the unchanged robot path
        r = self.s.robot_call(s.tool, args)
        self.guard.record(s.tool, args, self.s)
        if reuse_key is not None and r.get("status") == "ok":
            self._readonly_cache[reuse_key] = r
        elif reuse_key is None:
            self._readonly_cache.clear()                 # anything that may change the world invalidates observations
        s.result = r; results[s.id] = (r.get("data") or {}) if isinstance(r.get("data"), dict) else {"data": r.get("data")}
        results[s.id].setdefault("status", r.get("status"))
        repeated = s.attempts > 1
        try:
            after_pose = self.s._pose()
        except Exception:
            after_pose = None
        self.tr.event("tool", step=s.id, tool=s.tool, args=args, status=r.get("status"),
                      message=str(r.get("message", ""))[:160], repeated=repeated,
                      before_pose=before_pose, after_pose=after_pose)
        self._capture_event(
            "03_Robot_Execution" if r.get("status") == "ok" else "05_Safety_and_Recovery",
            plan.goal, tool=s.tool,
            status="LIVE VERIFIED" if r.get("status") == "ok" else "FAILED",
            result=r, label=f"{s.id}_{r.get('status', 'unknown')}",
        )
        # fall reflex (the only non-plan action)
        try: fallen = self.s._pose()["fallen"]
        except Exception: fallen = False
        if fallen:
            self.tr.event("reflex", reflex="stand_up", step=s.id)
            self.s.robot_call("stand_up", {})
        # verify from the session's true observations
        ok, detail = spec.verify(args, r, self.s)
        self.tr.event("verify", step=s.id, ok=bool(ok), detail=detail)
        if ok: s.status = "done"; return "ok"
        s.status = "failed"; return "fail"

    def _remaining_invalid(self, plan):
        """Issues of the not-yet-run steps against the LIVE facts (done steps' effects are what the facts now show)."""
        from .validator import _forward_sim
        from .plan import Plan as _Plan
        rest = [st for st in plan.steps if st.status not in ("done", "skipped")]
        if not rest:
            return []
        done = {st.id for st in plan.steps if st.status in ("done", "skipped")}
        import copy
        sub = _Plan(goal=plan.goal, goal_struct=plan.goal_struct, feasible=True,
                    steps=[copy.copy(st) for st in rest])
        for st in sub.steps:
            st.after = [a for a in st.after if a not in done]
        try:
            return _forward_sim(sub, set(mspec.facts(self.s)), ())
        except Exception:
            return []

    def _repair(self, plan, failed, instruction, kind="failure"):
        self._repairs += 1
        done_ids = [st.id for st in plan.steps if st.status == "done"]
        cause = self._attribute_cause(failed.result)
        # Feature 7: structured root-cause attribution over the whole trace (earliest contributing step).
        try:
            from . import root_cause as rc
            rcause = rc.attribute(plan.steps, failed_step_id=failed.id)
            self.tr.event("root_cause", **rcause.as_dict())
        except Exception:
            rcause = None
        self.tr.event("repair", step=failed.id, cause=cause, n=self._repairs,
                      root_cause=(rcause.label if rcause else None),
                      earliest_step=(rcause.earliest_step if rcause else None))
        from .schema import plan_json_schema
        schema = plan_json_schema(self.registry, strict=True)
        facts = mspec.facts(self.s)
        msg = prompts.repair_prompt(self.pad.render(plan) if self.pad else plan.pseudo_code(), {"id": failed.id, "tool": failed.tool, "args": failed.args},
                                    expected="step verified", observed=failed.result, cause=cause,
                                    state=self._state(), memory_brief=self._memory_brief(instruction) if self.cfg.use_memory else "",
                                    facts=facts, done_ids=done_ids, scene_brief=self._scene_brief())
        messages = [{"role": "system", "content": prompts.system_prompt(self.registry)}, {"role": "user", "content": msg}]
        d, raw, mode = self.llm.plan(messages, schema)
        self.tr.event("llm", mode=mode, got_json=d is not None, repair=self._repairs)
        reason = str((failed.result or {}).get("message", ""))
        if d is None:
            if self.pad: self.pad.replan(reason, kind, False, "no plan from the provider")
            return None
        new = Plan.from_dict(d)
        if not new.feasible:
            if self.pad: self.pad.replan(reason, kind, False, f"planner refused: {new.refusal_reason}")
            return None
        if self.cfg.drift_guard and self._goal_key and new.goal_struct:
            from .voting import plan_key, same_goal
            k_new = plan_key(new)
            # same verb, object and destination (constraints may be refined, and the source may change with the world:
            # fix log #112)
            if self._goal_key[0] and not same_goal(getattr(self, "_goal_struct", {}), new.goal_struct, new.steps,
                                                        getattr(self, "_goal_steps", None)):
                self.counters["drift_rejected"] += 1
                # the rejected steps are logged too: plan_repair4 (9 Dec) could not be judged without them (#128)
                self.tr.event("drift_rejected", original=list(self._goal_key[:2]), proposed=list(k_new[:2]),
                              proposed_goal_struct=new.goal_struct,
                              proposed_steps=[{"id": st.id, "tool": st.tool, "args": st.args} for st in new.steps])
                if self.pad: self.pad.replan(reason, kind, False, f"goal drift rejected: {k_new[:2]} != {self._goal_key[:2]}")
                return None
        issues = validate(new, self.registry, facts, done_ids=done_ids)
        self.tr.event("validate", repair=self._repairs, issues=[i.as_dict() for i in issues])
        if issues:
            if self.pad: self.pad.replan(reason, kind, False, "; ".join(i.msg for i in issues[:3]))
            return None
        # splice: keep done steps, append the new ones with fresh ids, bump revision
        done_steps = [st for st in plan.steps if st.status == "done"]
        existing = {st.id for st in plan.steps}
        new_ids = {st.id for st in new.steps}
        rename = {}
        for st in new.steps:
            if st.id in existing:
                rename[st.id] = f"{st.id}_r{self._repairs}"
                st.id = rename[st.id]
        # a dependency names a step of the repaired plan when it has that id, else a done step of the old plan (fix log #120)
        for st in new.steps:
            st.after = [rename.get(a, a) if a in new_ids else a for a in st.after]
        merged = Plan(goal=plan.goal, goal_struct=plan.goal_struct, feasible=True, steps=done_steps + new.steps,
                      done_when=plan.done_when, revision=plan.revision + 1)
        self.tr.event("plan", plan=merged.to_dict(), spliced=True)
        # the failed/invalidated step is superseded by the new steps
        failed.status = "skipped" if failed.status != "done" else failed.status
        merged.steps = [st for st in merged.steps if st.id != failed.id]
        if self.pad:
            self.pad.replan(reason, kind, True); self.pad.set_plan(merged)
        return merged

    @staticmethod
    def _attribute_cause(result):
        st = (result or {}).get("status"); msg = str((result or {}).get("message", "")).lower()
        if "fell" in msg or "fallen" in msg: return "fallen"
        if st == "vetoed" or "guard" in msg or "no-go" in msg or "too close" in msg: return "guard veto / obstacle"
        if st == "blocked": return "loop"
        if "no safe path" in msg or "not found" in msg or "not visible" in msg or "outside the house" in msg: return "not reachable / not found"
        if "precondition" in msg or "stopped" in msg: return "precondition"
        if "timeout" in msg or "no progress" in msg or "drift" in msg: return "timeout / drift"
        return "unknown"

    # ---- helpers ----
    def _ancestors(self, plan, sid):
        anc, stack = set(), list((plan.by_id(sid).after if plan.by_id(sid) else []))
        while stack:
            a = stack.pop()
            if a in anc: continue
            anc.add(a); st = plan.by_id(a)
            if st: stack += st.after
        return anc

    def _state(self):
        try: return self.s._pose()
        except Exception: return {}

    def _memory_brief(self, instruction):
        if self.memory is None: return ""
        try:
            tb = self.s.task_memory(instruction=instruction) if hasattr(self.s, "task_memory") else {}
            return tb.get("brief", "") if isinstance(tb, dict) else ""
        except Exception:
            return ""

    def _scene_brief(self):
        try:
            graph = self.s.scene_graph(include_memory=False)
            observed = graph.get("observed", {})
            inferred = graph.get("inferred", {})
            unknown = graph.get("unknown", {})
            visible = observed.get("visible_items") or []
            lines = [
                "Observed:",
                f"- room={observed.get('room')}",
                f"- visible_items={json.dumps(visible, default=str)}",
                f"- obstacle_scan={json.dumps(observed.get('obstacle_scan'), default=str)}",
                "Inferred:",
                f"- room_object_relations={json.dumps(inferred.get('room_object_relations', [])[:20], default=str)}",
                "Unknown:",
                f"- {json.dumps(unknown, sort_keys=True, default=str)}",
            ]
            return "\n".join(lines)
        except Exception:
            return ""

    def _say(self, text):
        self.said.append(text)
        # prefer a real say tool if present, else just record it
        if "say" in (self.registry if isinstance(self.registry, dict) else {}):
            try: self.s.robot_call("say", {"text": text})
            except Exception: pass

    def _llm_wait(self):
        return float(getattr(self.llm, "wait_s", 0.0) or 0.0) if self.llm is not None else 0.0

    def _exec_elapsed(self):
        """Seconds of execution so far, without provider rate-limit waits (see _execute)."""
        t0 = getattr(self, "_exec_t0", None)
        if t0 is None:
            return self.tr.metrics()["wall_s"]
        return max(0.0, time.time() - t0 - (self._llm_wait() - self._wait0))

    def _finish(self, plan, status, success):
        try:
            if self.memory is not None and hasattr(self.s, "record_episode"):
                self.s.record_episode(plan.goal or "", {"status": "ok" if success else status}, provenance={"source": "metatool"})
        except Exception: pass
        m = self.tr.metrics({"status": status, "revision": plan.revision})
        if self.llm is not None: m.update(self.llm.metrics())
        m.update(self.counters)
        m["loop_blocked"] = self.guard.blocked
        if getattr(self, "_abort_reason", None):
            m["abort_reason"] = self._abort_reason
        if self.pad is not None:
            self.pad.finish(plan, status, success)
            m["scratchpad"] = self.pad.path
        self.tr.event("done", status=status, success=success, metrics=m)
        try:
            final_pose = self.s._pose()
        except Exception:
            final_pose = None
        self._capture_event("04_Task_Execution", plan.goal, tool="metatool",
                            status="LIVE VERIFIED" if success else status,
                            result={"status": status, "success": success},
                            label="complete")
        root_causes = [e for e in self.tr.records if e.get("event") == "root_cause"]
        certificate = {
            "schema": "orbit.task_certificate/v1",
            "success": bool(success),
            "status": status,
            "goal": plan.goal,
            "revision": plan.revision,
            "steps": [{"id": s.id, "tool": s.tool, "status": s.status,
                       "result_status": (s.result or {}).get("status")} for s in plan.steps],
            "metrics": m,
            "root_causes": root_causes,
            "final_pose": final_pose,
            "safety": {"deterministic_guard_applied": True},
        }
        self.tr.close()
        return RunResult(success=success, status=status, plan=plan.to_dict(),
                         steps=[{"id": s.id, "tool": s.tool, "status": s.status,
                                 "result_status": (s.result or {}).get("status")} for s in plan.steps],
                         said=list(self.said), metrics=m, certificate=certificate)

    def _capture_event(self, category, instruction, tool=None, status="NOT TESTED",
                       result=None, label="event"):
        """Optionally capture evidence without changing execution semantics."""
        if os.environ.get("ORBIT_EVIDENCE_CAPTURE", "").strip().lower() not in ("1", "true", "yes", "on"):
            return
        try:
            from orbit_ros.nao.screenshot import capture_session
            capture_session(
                self.s, category=category, scenario="metatool",
                instruction=instruction, tool=tool, execution_status=status,
                result=result, label=label,
                llm_provider=getattr(self.llm, "provider", None),
                llm_model=getattr(self.llm, "model", None),
            )
        except (OSError, RuntimeError, ValueError) as exc:
            self.tr.event("evidence_capture", status="NOT TESTED",
                          category=category, message=f"{type(exc).__name__}: {exc}")
