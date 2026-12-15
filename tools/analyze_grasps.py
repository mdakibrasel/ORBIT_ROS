"""Compare live chocolate-box grasp attempts that held the box with those that missed (fix log #104).

    python tools/analyze_grasps.py <run dir with grasp_attempts.json> [...]  [--json out.json]

Reads the per-attempt diagnostics recorded by WebotsNao.grasp_chocolate_box (hand and box pose at start, after the
approach, after closing and after lifting; finger contacts per side at every closing step) and prints, per attempt and
per outcome group: the box-to-hand offset in the robot frame (forward, lateral, up) and in the hand frame after the
approach, the hand orientation, which side touched the box during closing, how far the box moved while the fingers
closed and while lifting. Only measured values are used; nothing is fitted or assumed.
"""
import json, math, os, statistics, sys


def load(dirs):
    out = []
    for d in dirs:
        p = os.path.join(d, "grasp_attempts.json")
        if not os.path.exists(p): continue
        for a in json.load(open(p, encoding="utf-8")):
            a["run"] = os.path.basename(os.path.normpath(d)); out.append(a)
    return out


def row(a):
    ph = (a.get("diagnostics") or {}).get("phases") or {}
    steps = (a.get("diagnostics") or {}).get("close_steps") or []
    ap, cl, li = ph.get("after_approach") or {}, ph.get("after_close") or {}, ph.get("after_lift") or {}
    mv = lambda p, q: (round(math.dist(p["box_world"], q["box_world"]), 4)
                       if p.get("box_world") and q.get("box_world") else None)
    return {"run": a["run"], "colour": a.get("colour"), "table": a.get("table"), "attempt": a.get("attempt"),
            "status": a.get("status"),
            "fwd_after_approach": ap.get("forward_offset_m"), "lat_after_approach": ap.get("lateral_offset_m"),
            "up_after_approach": (ap.get("box_minus_hand_robot_m") or [None] * 3)[2],
            "in_hand_after_approach": ap.get("box_minus_hand_in_hand_frame_m"),
            "hand_rpy": ap.get("hand_rpy_robot_deg"), "box_yaw": (ap.get("box_rpy_world_deg") or [None] * 3)[2],
            "box_moved_closing_m": mv(ap, cl) if ap and cl else None,
            "box_moved_lifting_m": mv(cl, li) if cl and li else None,
            "first_finger_side_step": next((i for i, s in enumerate(steps) if s["finger_side"]), None),
            "first_thumb_side_step": next((i for i, s in enumerate(steps) if s["thumb_side"]), None),
            "close_steps": len(steps), "message": (a.get("message") or "")[:90]}


def main():
    args = [x for x in sys.argv[1:] if not x.startswith("--")]
    out_json = sys.argv[sys.argv.index("--json") + 1] if "--json" in sys.argv else None
    if out_json in args: args.remove(out_json)
    rows = [row(a) for a in load(args) if (a.get("diagnostics") or {}).get("phases")]
    for r in rows:
        print(json.dumps(r))
    groups = {}
    for r in rows: groups.setdefault("held" if r["status"] == "ok" else "missed", []).append(r)
    summary = {}
    for g, rs in groups.items():
        def stat(k):
            v = [r[k] for r in rs if isinstance(r[k], (int, float))]
            return {"n": len(v), "min": min(v), "median": statistics.median(v), "max": max(v)} if v else {"n": 0}
        summary[g] = {k: stat(k) for k in ("fwd_after_approach", "lat_after_approach", "up_after_approach",
                                           "box_moved_closing_m", "box_moved_lifting_m",
                                           "first_finger_side_step", "first_thumb_side_step")}
        summary[g]["attempts"] = len(rs)
    print(json.dumps(summary, indent=1))
    if out_json:
        json.dump({"attempts": rows, "summary": summary}, open(out_json, "w", encoding="utf-8"), indent=1)


if __name__ == "__main__":
    main()
