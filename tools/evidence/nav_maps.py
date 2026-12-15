"""Navigation maps, cleaning coverage maps and navigation metrics from a real ORBIT session log.

Source: results_mcp/nao_session_<stamp>_<pid>.jsonl, written live by HumanoidSession._log. Nothing is drawn by hand:
  planned route  (blue)   = the A* routes the session logged ("route" events) for the task,
  actual route   (green)  = the Supervisor-measured pose after every motion ("motion" events),
  replanning     (orange) = "replan" events (robot pose when the route was replanned, with the reason),
  obstacles      (red)    = sonar / camera sightings, bumps and no-go zones listed in the replan and debug events,
  coverage                = the verified coverage grid ("coverage" events, written after every cleaning tool).
The house (rooms, walls, door gaps, entrance door, windows, furniture, tables, home station) is drawn from house.py, the
same module that generates the Webots world. Sessions that predate the last house-layout change are drawn on the current
house and stamped with a visible warning.

    python tools/evidence/nav_maps.py results_mcp/nao_session_20261204T222125Z_3752.jsonl [--out results] [--min-motions 3]

Writes results/graphs/navigation/<session>/<NN>_<tool>.png, results/graphs/cleaning/<session>/coverage_<NN>.png,
results/datasets/trajectories/<session>/<NN>_<tool>.json (the plotted data and metrics) and a metrics.csv per session.
"""
from __future__ import annotations

import argparse, csv, json, math, os, sys

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT)

from orbit_ros.nao import house  # noqa: E402

HOUSE_MODEL_SINCE = 1796406000.0      # 2026-12-04 17:40 UTC: entrance moved to the living room, home station added
BLUE, GREEN, RED, ORANGE = "#1a73e8", "#188038", "#d93025", "#f29900"
ROOM_FILL = {"parquet_light": "#f6efe4", "kitchen_tiles": "#eef2f5", "parquet_dark": "#ece2d6", "bath_tiles": "#e6f2f4"}
NAV_TOOLS_SKIP = {"get_pose", "get_status", "debug_view", "dock_status", "house_info", "get_map"}


# --------------------------------------------------------------------------------------------------------- parsing
def read_events(path):
    with open(path, encoding="utf-8") as fh:
        for line in fh:
            line = line.strip()
            if line:
                try: yield json.loads(line)
                except json.JSONDecodeError: continue


def segments(path):
    """Group the log into one segment per completed tool call: the events logged since the previous call event."""
    buf, out = [], []
    for e in read_events(path):
        if e.get("event") == "call":
            out.append({"call": e, "events": buf}); buf = []
        elif e.get("event") == "load_scene":
            buf = [e]
        else:
            buf.append(e)
    return out


def _xy(p): return (float(p["x"]), float(p["y"]))


def analyse(seg):
    ev, call = seg["events"], seg["call"]
    motions = [e for e in ev if e.get("event") == "motion" and isinstance(e.get("pose"), dict) and "x" in e["pose"]]
    routes = [e for e in ev if e.get("event") == "route" and e.get("route")]
    replans = [e for e in ev if e.get("event") == "replan" and isinstance(e.get("pose"), dict) and "x" in e["pose"]]
    obstacles, seen = [], set()
    for e in ev:
        for kind, rows in ((e.get("obstacles") or {}).items() if isinstance(e.get("obstacles"), dict) else []):
            for o in rows or []:
                if "x" in o and "y" in o:
                    key = (kind, round(o["x"], 2), round(o["y"], 2))
                    if key not in seen:
                        seen.add(key); obstacles.append({"kind": kind, "x": o["x"], "y": o["y"], "radius": o.get("radius")})
    trail = [_xy(m["pose"]) for m in motions]
    yaws = [float(m["pose"].get("yaw_deg", 0.0)) for m in motions]
    start = None
    if routes: start = tuple(routes[0]["route"][0])
    elif replans: start = _xy(replans[0]["pose"])
    if start is not None and trail and math.dist(start, trail[0]) < 0.6: trail = [start] + trail
    legs = [e for e in routes if not e.get("replans")]            # replans == 0: the plan for a new leg / goal
    planned = [tuple(p) for e in (legs or routes[:1]) for p in e["route"]]
    goal = None
    for e in reversed(routes + motions):
        t = e.get("target")
        if isinstance(t, dict) and "x" in t: goal = (t["x"], t["y"], t.get("label")); break
    length = lambda pts: sum(math.dist(a, b) for a, b in zip(pts, pts[1:]))
    t0 = (ev[0].get("t") if ev else None) or call.get("t"); t1 = call.get("t")
    final = trail[-1] if trail else None
    m = {
        "tool": call["call"].get("tool"), "args": call["call"].get("args"), "status": call.get("status"),
        "message": str(call.get("message", ""))[:200], "motions": len(motions), "replans": len(replans),
        "routes_planned": len(routes), "planned_length_m": round(sum(length([tuple(p) for p in e["route"]]) for e in (legs or routes[:1])), 3) if routes else None,
        "legs": len(legs),
        "actual_length_m": round(length(trail), 3) if len(trail) > 1 else None,
        "duration_s": round(t1 - t0, 1) if t0 and t1 else None,
        "final_xy": [round(v, 3) for v in final] if final else None,
        "goal_xy": [goal[0], goal[1]] if goal else None, "goal_label": goal[2] if goal else None,
        "final_error_m": round(math.dist(final, goal[:2]), 3) if final and goal else None,
        "final_yaw_deg": round(yaws[-1], 1) if yaws else None,
        "cleaning_motions": sum(1 for e in motions if e.get("cleaning_active")),
        "falls": sum(1 for e in motions if e["pose"].get("fallen")), "t_start": t0, "t_end": t1,
    }
    return {"metrics": m, "planned": planned, "legs": [[tuple(p) for p in e["route"]] for e in (legs or routes[:1])],
            "all_routes": [[tuple(p) for p in r["route"]] for r in routes if r.get("replans")],
            "trail": trail, "yaws": yaws, "replans": [{"xy": _xy(r["pose"]), "reason": r.get("reason")} for r in replans],
            "obstacles": obstacles}


# --------------------------------------------------------------------------------------------------------- drawing
def draw_house(ax, labels=True):
    from matplotlib.patches import Rectangle, Circle
    ax.set_facecolor("#e8eaed")
    for name, (_, (x1, y1, x2, y2), mat) in house.ROOMS.items():
        ax.add_patch(Rectangle((x1, y1), x2 - x1, y2 - y1, facecolor=ROOM_FILL.get(mat, "#f1f3f4"), edgecolor="none", zorder=0))
        if labels:
            ax.text(x1 + 0.12, y1 + 0.1, name.replace("_", " ").upper(), ha="left", va="bottom", fontsize=9.5,
                    color="#5f6368", fontweight="bold", zorder=6,
                    bbox=dict(boxstyle="round,pad=0.25", facecolor="white", edgecolor="#dadce0", alpha=0.9))
    for it in house.ITEMS:
        label = it["label"]
        if "chocolate box" in label:
            c = it.get("color") or (0.5, 0.5, 0.5)
            ax.add_patch(Rectangle((it["x"] - 0.04, it["y"] - 0.04), 0.08, 0.08, facecolor=c, edgecolor="#3c4043", lw=0.3, zorder=4))
            continue
        table = label.startswith("table ")
        face = "#d7b98e" if table else ("#dadce0" if it.get("obstacle") else "none")
        edge = "#a07a4f" if table else ("#9aa0a6" if it.get("obstacle") else "#bdc1c6")
        # sx / sy are the world-aligned footprint (the planner's obstacle box); "rot" only turns the Webots model
        ax.add_patch(Rectangle((it["x"] - it["sx"] / 2, it["y"] - it["sy"] / 2), it["sx"], it["sy"], facecolor=face, edgecolor=edge, lw=0.6,
                               ls="-" if it.get("obstacle") or table else "--", zorder=2 if it.get("obstacle") else 1))
        if labels and table:
            # beside the table on the side facing the middle of its room, so the label never covers the boxes
            rx1, ry1, rx2, ry2 = next((r for _, r, _ in house.ROOMS.values()
                                       if r[0] <= it["x"] <= r[2] and r[1] <= it["y"] <= r[3]), (0, 0, house.W, house.H))
            if it["sx"] >= it["sy"]:
                below = it["y"] > (ry1 + ry2) / 2
                ax.text(it["x"], it["y"] + (-1 if below else 1) * (it["sy"] / 2 + 0.06), label, ha="center",
                        va="top" if below else "bottom", fontsize=8, color="#7a5a32", zorder=6, fontweight="bold")
            else:
                left = it["x"] > (rx1 + rx2) / 2
                ax.text(it["x"] + (-1 if left else 1) * (it["sx"] / 2 + 0.06), it["y"], label, ha="right" if left else "left",
                        va="center", fontsize=8, color="#7a5a32", zorder=6, fontweight="bold", rotation=90)
        elif labels and it.get("obstacle") and it["sx"] * it["sy"] > 0.45:
            text = label.replace(" ", "\n") if it["sx"] < 1.2 and len(label) > 9 else label   # keep inside narrow items
            ax.text(it["x"], it["y"], text, ha="center", va="center", fontsize=7.5, color="#5f6368", zorder=3)
    for x1, y1, x2, y2 in house.WALLS:
        ax.plot([x1, x2], [y1, y2], color="#3c4043", lw=3.2, solid_capstyle="butt", zorder=5)
    for x1, y1, x2, y2, *_ in house.WINDOWS:
        ax.plot([x1, x2], [y1, y2], color="#8ab4f8", lw=3.2, solid_capstyle="butt", zorder=6)
    for x1, y1, x2, y2, *_ in house.DOORS:
        ax.plot([x1, x2], [y1, y2], color="#8d5524", lw=3.2, solid_capstyle="butt", zorder=6)
        if labels: ax.text(x1 - 0.12, (y1 + y2) / 2, "entrance", rotation=90, ha="right", va="center", fontsize=8, color="#8d5524")
    hx, hy = house.HOME_STATION["park"]
    ax.add_patch(Circle((hx, hy), 0.21, facecolor="#cdeee9", edgecolor="#12a4a4", lw=1.0, zorder=3))
    if labels: ax.text(hx, hy - 0.32, "home station", ha="center", va="top", fontsize=8, color="#0b7f7f", zorder=3)
    ax.set_xlim(-0.35, house.W + 0.35); ax.set_ylim(-0.35, house.H + 0.35); ax.set_aspect("equal")
    ax.set_xlabel("x (m, Webots world)", fontsize=10); ax.set_ylabel("y (m, Webots world)", fontsize=10)
    ax.tick_params(labelsize=9); ax.grid(False)


def _route_line(ax, pts, colour, lw, z, label=None, ls="-"):
    xs, ys = zip(*pts)
    ax.plot(xs, ys, color="white", lw=lw + 2.6, solid_capstyle="round", solid_joinstyle="round", zorder=z, ls=ls)
    ax.plot(xs, ys, color=colour, lw=lw, solid_capstyle="round", solid_joinstyle="round", zorder=z + 0.1, label=label, ls=ls)


def draw_navigation(a, title, out_png, caveat=None, source=None):
    import matplotlib; matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D
    fig, ax = plt.subplots(figsize=(9.6, 8.6), dpi=200)
    draw_house(ax)
    m = a["metrics"]
    for r in a["all_routes"]:
        _route_line(ax, r, BLUE, 1.4, 7, ls=(0, (3, 2)))
    for r in a["legs"]:
        if len(r) > 1: _route_line(ax, r, BLUE, 2.6, 8)
    if len(a["trail"]) > 1: _route_line(ax, a["trail"], GREEN, 2.0, 9)
    for o in a["obstacles"]:
        if o["kind"] == "no_go_zones" and o.get("radius"):
            from matplotlib.patches import Circle
            ax.add_patch(Circle((o["x"], o["y"]), o["radius"], facecolor=RED, alpha=0.18, edgecolor=RED, zorder=7))
        ax.plot(o["x"], o["y"], marker="X", ms=9, color=RED, mec="white", mew=1.0, zorder=11)
    for k, r in enumerate(a["replans"], 1):
        ax.plot(*r["xy"], marker="o", ms=11, color=ORANGE, mec="white", mew=1.2, zorder=12)
        ax.text(*r["xy"], str(k), ha="center", va="center", fontsize=6.5, color="white", fontweight="bold", zorder=13)
    if a["trail"]:
        sx, sy = a["trail"][0]; ex, ey = a["trail"][-1]
        ax.plot(sx, sy, marker="o", ms=12, color=GREEN, mec="white", mew=1.6, zorder=14)
        ax.text(sx, sy, "A", ha="center", va="center", fontsize=7, color="white", fontweight="bold", zorder=15)
        if a["yaws"]:
            yaw = math.radians(a["yaws"][-1])
            ax.annotate("", xy=(ex + 0.35 * math.cos(yaw), ey + 0.35 * math.sin(yaw)), xytext=(ex, ey), zorder=15,
                        arrowprops=dict(arrowstyle="-|>", color="#202124", lw=1.3))
        ax.plot(ex, ey, marker="o", ms=8, color="#202124", mec="white", mew=1.2, zorder=14)
    if m["goal_xy"]:
        ax.plot(*m["goal_xy"], marker="v", ms=13, color=RED, mec="white", mew=1.4, zorder=14)
        ax.text(m["goal_xy"][0], m["goal_xy"][1] + 0.22, "B", ha="center", va="bottom", fontsize=7.5, color=RED, fontweight="bold", zorder=15)
    # the legend lists only what this map really contains
    handles = [Line2D([], [], color=BLUE, lw=2.6, label="planned route (A*)"),
               Line2D([], [], color=GREEN, lw=2.0, label="measured path (Supervisor pose after each motion)"),
               Line2D([], [], marker="o", ls="", color=GREEN, ms=9, label="A: start"),
               Line2D([], [], marker="v", ls="", color=RED, ms=10, label="B: goal"),
               Line2D([], [], marker="o", ls="", color="#202124", ms=7, label="final pose (arrow: heading)")]
    if a["all_routes"]: handles.insert(1, Line2D([], [], color=BLUE, lw=1.4, ls=(0, (3, 2)), label="re-planned route"))
    if a["replans"]: handles.append(Line2D([], [], marker="o", ls="", color=ORANGE, ms=9, label="replanning point"))
    if a["obstacles"]: handles.append(Line2D([], [], marker="X", ls="", color=RED, ms=9, label="obstacle sighting / bump"))
    ax.legend(handles=handles, loc="upper center", bbox_to_anchor=(0.5, -0.075), ncol=2, fontsize=9, frameon=False,
              handlelength=2.2, columnspacing=2.0)
    ax.set_title(title, fontsize=11, loc="left")
    facts = (f"status: {m['status']}   motions: {m['motions']}   replans: {m['replans']}   "
             f"planned: {m['planned_length_m']} m   travelled: {m['actual_length_m']} m   "
             f"time: {m['duration_s']} s   final error: {m['final_error_m']} m")
    fig.text(0.01, 0.012, facts + (f"\nsource: {source}" if source else ""), fontsize=8.5, color="#5f6368", va="bottom")
    if caveat:
        ax.text(0.5, 0.5, caveat, transform=ax.transAxes, ha="center", va="center", fontsize=10, color=RED, alpha=0.55,
                rotation=25, zorder=20, fontweight="bold")
    fig.subplots_adjust(left=0.08, right=0.98, top=0.955, bottom=0.215)
    os.makedirs(os.path.dirname(out_png), exist_ok=True)
    fig.savefig(out_png); plt.close(fig)


def draw_coverage(cov, free, trail, title, out_png, source=None):
    import matplotlib; matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle, Patch
    from matplotlib.lines import Line2D
    cell = cov["cell_m"]; covered = {tuple(c) for c in cov["covered"]}
    fig, ax = plt.subplots(figsize=(11, 7.4), dpi=170)
    draw_house(ax, labels=True)
    per_room = {}
    for i, j, room in free:
        done = (i, j) in covered
        per_room.setdefault(room, [0, 0]); per_room[room][0] += 1; per_room[room][1] += done
        ax.add_patch(Rectangle((i * cell, j * cell), cell, cell, facecolor="#34a853" if done else "#ea4335",
                               alpha=0.45 if done else 0.28, edgecolor="none", zorder=1.5))
    if len(trail) > 1:
        xs, ys = zip(*trail); ax.plot(xs, ys, color="#174ea6", lw=0.7, alpha=0.75, zorder=9)
    total = sum(v[0] for v in per_room.values()); done = sum(v[1] for v in per_room.values())
    rows = "   ".join(f"{r.replace('_', ' ')}: {100 * d / n:.0f}%" for r, (n, d) in sorted(per_room.items()) if n)
    ax.legend(handles=[Patch(facecolor="#34a853", alpha=0.45, label="covered by the brush (verified grid)"),
                       Patch(facecolor="#ea4335", alpha=0.28, label="free floor not covered"),
                       Patch(facecolor="#dadce0", edgecolor="#9aa0a6", label="furniture (not cleanable)"),
                       Line2D([], [], color="#174ea6", lw=0.9, label="robot path during the task")],
              loc="upper left", bbox_to_anchor=(1.01, 1.0), fontsize=7, frameon=False)
    ax.set_title(title, fontsize=9.5, loc="left")
    fig.text(0.01, 0.015, f"coverage of free floor: {100 * done / total:.1f}% ({done}/{total} cells of {cell * 100:.0f} cm)   {rows}"
             + (f"\nsource: {source}" if source else ""), fontsize=6.5, color="#5f6368", va="bottom")
    fig.tight_layout(rect=(0, 0.05, 1, 1))
    os.makedirs(os.path.dirname(out_png), exist_ok=True)
    fig.savefig(out_png); plt.close(fig)
    return {"covered_cells": done, "free_cells": total,
            "per_room": {r: {"free": n, "covered": d, "pct": round(100 * d / n, 1) if n else None} for r, (n, d) in per_room.items()}}


# --------------------------------------------------------------------------------------------------------- main
def _rel(p):
    """Path relative to the repository, or absolute when it lies on another drive (Windows)."""
    try: return os.path.relpath(p, ROOT).replace("\\", "/")
    except ValueError: return os.path.abspath(p).replace("\\", "/")


def process(log_path, out_root, min_motions=3, tools=None):
    sid = os.path.splitext(os.path.basename(log_path))[0].replace("nao_session_", "")
    segs = segments(log_path)
    first_t = next((e.get("t") for s in segs for e in s["events"] if e.get("t")), None)
    caveat = "drawn on the current house model\n(the session predates the 4 Dec layout change)" \
        if first_t and first_t < HOUSE_MODEL_SINCE else None
    src = _rel(log_path)
    rows, free, written = [], None, []
    nav_dir = os.path.join(out_root, "graphs", "navigation", sid)
    data_dir = os.path.join(out_root, "datasets", "trajectories", sid)
    os.makedirs(data_dir, exist_ok=True)
    session_trail = []
    for k, seg in enumerate(segs, 1):
        a = analyse(seg); m = a["metrics"]
        session_trail += a["trail"]
        for e in seg["events"]:
            if e.get("event") == "coverage":
                if e.get("free"): free = e["free"]
                if free:
                    out = os.path.join(out_root, "graphs", "cleaning", sid, f"coverage_{k:03d}_{m['tool']}.png")
                    stats = draw_coverage(e, free, a["trail"], f"Cleaning coverage after {m['tool']} {json.dumps(m['args'])}  "
                                          f"[{m['status']}]  (session {sid})", out, source=src)
                    with open(os.path.join(data_dir, f"coverage_{k:03d}_{m['tool']}.json"), "w", encoding="utf-8") as fh:
                        json.dump({"tool": m["tool"], "args": m["args"], "status": m["status"], **stats,
                                   "covered": e["covered"], "source": src}, fh)
                    written.append(out)
        if m["tool"] in NAV_TOOLS_SKIP or m["motions"] < min_motions: continue
        if tools and m["tool"] not in tools: continue
        name = f"{k:03d}_{m['tool']}"
        title = f"{m['tool']} {json.dumps(m['args'])}  ->  {m['status']}   (session {sid}, call {k})"
        png = os.path.join(nav_dir, name + ".png")
        draw_navigation(a, title, png, caveat=caveat, source=src)
        with open(os.path.join(data_dir, name + ".json"), "w", encoding="utf-8") as fh:
            json.dump({**a, "source": src, "house_model_caveat": caveat}, fh)
        rows.append(m); written.append(png)
    if rows:
        os.makedirs(nav_dir, exist_ok=True)
        with open(os.path.join(nav_dir, "metrics.csv"), "w", newline="", encoding="utf-8") as fh:
            w = csv.DictWriter(fh, fieldnames=list(rows[0].keys())); w.writeheader()
            for r in rows: w.writerow({k: (json.dumps(v) if isinstance(v, (dict, list)) else v) for k, v in r.items()})
    return rows, written


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("logs", nargs="+")
    ap.add_argument("--out", default=os.path.join(ROOT, "results"))
    ap.add_argument("--min-motions", type=int, default=3)
    ap.add_argument("--tools", nargs="*")
    a = ap.parse_args()
    for log in a.logs:
        rows, written = process(log, a.out, a.min_motions, a.tools)
        print(f"{log}: {len(rows)} navigation maps, {len(written) - len(rows)} coverage maps")


if __name__ == "__main__":
    main()
