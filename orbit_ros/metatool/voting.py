"""Consistency voting over normalized goals/constraints for the meta-tool (Phase 17, feature 5). Pure code.

Given K candidate plans (each already schema-valid), group them by a STABLE normalized key built from the goal
verb, resolved target names and constraints, then return the plan from the largest group. The winning plan is still
subject to the full validation, safety-gate, contract and verification pipeline downstream; voting only chooses which
candidate to carry forward. This does NOT implement unsupported self-critique.

normalize_key(goal_struct) -> a hashable tuple (verb, sorted targets, sorted constraints, sorted negations).
vote(plans) -> (winning_plan, tally) where tally maps key -> count."""
from __future__ import annotations
from collections import Counter


def _norm_list(xs):
    return tuple(sorted(str(x).strip().lower().replace(" ", "_") for x in (xs or []) if str(x).strip()))


def normalize_key(goal_struct):
    gs = goal_struct or {}
    verb = str(gs.get("verb", "")).strip().lower()
    return (verb, _norm_list(gs.get("targets")), _norm_list(gs.get("constraints")), _norm_list(gs.get("negations")))


# Drift guard of a repaired plan (fix log #112). The prompt asks for a list of targets, but the model also returns a
# dict of roles; normalize_key then compares only the dict's KEY names, so a repair that kept the goal but wrote
# "from_table"/"to_table" instead of "from"/"to" was rejected as drift (live 9 Dec, plan_repair_20261209T055321Z), while
# a repair that changed the object or the destination under the same key names would have passed. same_goal compares
# roles: synonyms map to one role, the verb and the set of roles must match, and every role's value must match except
# the SOURCE, which is exactly what a change in the world can make the repair update (the box was moved elsewhere).
_ROLE = {"object": "object", "item": "object", "box": "object", "thing": "object",
         "from": "from", "from_table": "from", "source": "from", "source_table": "from", "origin": "from",
         "to": "to", "to_table": "to", "destination": "to", "dest": "to", "destination_table": "to",
         "target_table": "to"}
_MAY_CHANGE = {"from"}


def _role(key):
    k = str(key).strip().lower().replace(" ", "_")
    return _ROLE.get(k, k)


def _value(v):
    s = " ".join(str(v).strip().lower().split())
    return s[4:] if s.startswith("the ") else s


def _same_value(a, b):
    """Two target values name the same thing: equal after normalisation, or a bare table number and "table N"."""
    a, b = _value(a).replace("_", " "), _value(b).replace("_", " ")
    return a == b or a == f"table {b}" or b == f"table {a}"


def _steps_confirm(steps, role, value):
    """The plan's steps name `role` (by an argument key that maps to it) and every such argument equals `value`."""
    seen = False
    for st in steps or ():
        args = st.get("args") if isinstance(st, dict) else getattr(st, "args", None)
        for k, v in (args or {}).items():
            if _role(k) == role:
                if not _same_value(v, value):
                    return False
                seen = True
    return seen


def _constraint_destination(goal_struct):
    """The destination a goal keeps in its constraints ({"to_table": 3}), or None."""
    constraints = goal_struct.get("constraints")
    if isinstance(constraints, dict):
        for k, v in constraints.items():
            if _role(k) == "to" and str(v).strip():
                return v
    return None


def _steps_destination(steps):
    """The one destination that the steps' arguments name, or None when they name none or several."""
    found = []
    for st in steps or ():
        args = st.get("args") if isinstance(st, dict) else getattr(st, "args", None)
        for k, v in (args or {}).items():
            if _role(k) == "to" and not any(_same_value(v, f) for f in found):
                found.append(v)
    return found[0] if len(found) == 1 else None


def same_goal(original, proposed, steps=None, original_steps=None):
    """True when a proposed goal_struct pursues the same goal as the original (see the note above).

    Mixed forms (fix log #128, live plan_repair4 9 Dec, `plan_repair_20261209T142216Z`): the original names roles
    ({object, from, to}) but the repair lists only target names (["red chocolate box"]); the old fallback compared the
    dict's KEY names with the list's values and rejected every such repair. Now every listed name must be one of the
    original's values (no new object or place), and each fixed role the list does not name (here the destination)
    must be confirmed by the repaired `steps`' arguments; without steps that confirm it the repair stays rejected.

    A list goal that names no destination takes it from `original_steps`, the validated steps of the first plan (fix log
    #143, live plan_repair8 14 Dec): the model often leaves it out of the goal but not out of the transfer step."""
    a, b = original or {}, proposed or {}
    if str(a.get("verb", "")).strip().lower() != str(b.get("verb", "")).strip().lower():
        return False
    ta, tb = a.get("targets"), b.get("targets")
    if isinstance(ta, dict) and isinstance(tb, dict):
        ra = {_role(k): _value(v) for k, v in ta.items()}
        rb = {_role(k): _value(v) for k, v in tb.items()}
        if set(ra) != set(rb):
            return False
        return all(ra[r] == rb[r] for r in ra if r not in _MAY_CHANGE)
    if isinstance(ta, dict) and isinstance(tb, (list, tuple, str)):
        ra = {_role(k): _value(v) for k, v in ta.items()}
        names = [x for x in ([tb] if isinstance(tb, str) else tb) if str(x).strip()]
        if not names or not all(any(_same_value(n, v) for v in ra.values()) for n in names):
            return False
        unnamed = {r: v for r, v in ra.items()
                   if r not in _MAY_CHANGE and not any(_same_value(n, v) for n in names)}
        return all(_steps_confirm(steps, r, v) for r, v in unnamed.items())
    to_a, to_b = _constraint_destination(a), _constraint_destination(b)
    if to_a is None:
        to_a = _steps_destination(original_steps)
    if isinstance(ta, (list, tuple, str)) and isinstance(tb, dict):
        # the reverse mix (fix log #139, live plan_repair6 14 Dec): the original lists names and keeps the tables in its
        # constraints, the repair names roles. Every fixed role must match, and nothing listed may disappear.
        names = [x for x in ([ta] if isinstance(ta, str) else ta) if str(x).strip()]
        rb = {_role(k): v for k, v in tb.items()}
        if not names or not all(any(_same_value(n, v) for v in rb.values()) for n in names):
            return False
        for r, v in rb.items():
            if r in _MAY_CHANGE or any(_same_value(n, v) for n in names):
                continue
            if r != "to" or to_a is None or not _same_value(v, to_a):
                return False
        if to_a is None:
            return True
        # the steps must not name another destination; when the repair's goal leaves it out, they must confirm it
        named = [(st.get("args") if isinstance(st, dict) else getattr(st, "args", None)) or {} for st in steps or ()]
        if "to" not in rb or any(_role(k) == "to" for args in named for k in args):
            return _steps_confirm(steps, "to", to_a)
        return True
    if to_a is not None and to_b is not None and not _same_value(to_a, to_b):
        return False                                     # same names, but the constraints name another destination
    if isinstance(ta, (list, tuple)) and isinstance(tb, (list, tuple)) and to_b is not None:
        # the original lists the tables with the object, the repair keeps them in its constraints (fix log #142, live
        # plan_repair7 14 Dec). Same goal only if both name exactly the same things, the destination is the one listed
        # last ("X from A to B") and the repaired steps go there.
        last = [x for x in ta if str(x).strip()][-1:]
        moved = [v for k, v in b["constraints"].items() if _role(k) in ("from", "to") and str(v).strip()]
        if (last and any(_same_value(v, last[0]) for v in moved) and len(moved) == len(b["constraints"])
                and all(any(_same_value(x, y) for y in [*tb, *moved]) for x in ta)
                and all(any(_same_value(y, x) for x in ta) for y in [*tb, *moved])):
            return _same_value(to_b, last[0]) and _steps_confirm(steps, "to", to_b)
    return normalize_key(a)[:2] == normalize_key(b)[:2]


def plan_key(plan):
    """Normalized key for a Plan (or dict). Refusals key on ('<refused>',) so they group together."""
    gs = getattr(plan, "goal_struct", None)
    if gs is None and isinstance(plan, dict):
        gs = plan.get("goal_struct")
    feasible = getattr(plan, "feasible", None)
    if feasible is None and isinstance(plan, dict):
        feasible = plan.get("feasible", True)
    if not feasible:
        return ("<refused>",)
    return normalize_key(gs)


def vote(plans):
    """Return (winning_plan, tally). Ties broken by the FIRST candidate in the winning group (stable)."""
    plans = [p for p in (plans or []) if p is not None]
    if not plans:
        return None, {}
    keys = [plan_key(p) for p in plans]
    tally = Counter(keys)
    # winning key: highest count, tie-break by earliest first appearance
    best_key, best_count, best_first = None, -1, len(plans)
    first_seen = {}
    for i, k in enumerate(keys):
        first_seen.setdefault(k, i)
    for k, c in tally.items():
        if c > best_count or (c == best_count and first_seen[k] < best_first):
            best_key, best_count, best_first = k, c, first_seen[k]
    winner = next(p for p, k in zip(plans, keys) if k == best_key)
    return winner, {str(k): c for k, c in tally.items()}


def agreement(plans):
    """Fraction of candidates that agree with the winning key (1.0 = unanimous). 0.0 for no plans."""
    plans = [p for p in (plans or []) if p is not None]
    if not plans:
        return 0.0
    _, tally = vote(plans)
    top = max(tally.values()) if tally else 0
    return round(top / len(plans), 3)
