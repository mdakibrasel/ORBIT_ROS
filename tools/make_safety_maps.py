"""Redraw the two safety-refusal maps of results_experiments/evidence_capture_20261205T163913Z with larger text for the
thesis (Figure "Safety refusals live in Webots"). Only logged data is used: the Supervisor trajectory saved by the run
(<key>_trajectory.json), the box position and the no-go zone from its summary.json, and the title the run printed.

The walls and furniture come from today's house.py. To make sure that is the house of 5 December, --check first redraws
each map with the run's own plot settings and compares it with the image the run saved: the redraw is used only if the
two are pixel-identical.

    python tools/make_safety_maps.py --check      # compare the original-style redraw with the run's images
    python tools/make_safety_maps.py              # --check, then write the large-text maps to docs/report/figures
"""
import json, os, sys
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle
from orbit_ros.nao import house

RUN = os.path.join(ROOT, "results_experiments", "evidence_capture_20261205T163913Z")
FIG = os.path.join(ROOT, "docs", "report", "figures")
TITLES = {  # exactly as printed by the run (tools/live/evidence_capture_live.py)
    "unmapped_obstacle": "unmapped obstacle: go_to_room(kitchen) -> rejected, 7 motions, 0 replans",
    "no_go_zone": "no go zone: go_to_room(kitchen) -> rejected, 0 motions, 0 replans",
}
OUT_NAMES = {"unmapped_obstacle": "safety_obstacle_path.png", "no_go_zone": "safety_no_go_zone_path.png"}


def scenario(key):
    s = json.load(open(os.path.join(RUN, "summary.json"), encoding="utf-8"))["scenarios"][key]
    points = [tuple(p) for p in json.load(open(os.path.join(RUN, f"{key}_trajectory.json"), encoding="utf-8"))]
    zone = (s.get("zone_set") or {}).get("no_go_zones", [None])[0]
    box = s["point_on_route"] if key == "unmapped_obstacle" else None
    return points, s.get("final_route"), zone, box


def draw(path, title, points, waypoints, zone, box, big):
    """big=False: the run's own settings (figsize 8x6.6, dpi 130, title 10 pt, legend 7 pt, default labels)."""
    fs = dict(title=15, legend=12.5, label=15, ticks=13.5) if big else None
    fig, ax = plt.subplots(figsize=(8, 6.6))
    for o in house.obstacles():
        ax.add_patch(Rectangle((o["x"] - o["sx"] / 2, o["y"] - o["sy"] / 2), o["sx"], o["sy"],
                               color="0.25" if o.get("wall") else "0.7", lw=0))
    if zone: ax.add_patch(Circle((zone["x"], zone["y"]), zone["r"], color="tab:red", alpha=0.25, label="no-go zone"))
    if box: ax.add_patch(Rectangle((box[0] - 0.15, box[1] - 0.15), 0.3, 0.3, color="tab:orange", label="unmapped box (not on the map)"))
    if waypoints:
        ax.plot([w[0] for w in waypoints], [w[1] for w in waypoints], "--", color="tab:blue", lw=1.5, label="route returned by the planner")
    if points:
        ax.plot([p[0] for p in points], [p[1] for p in points], color="tab:green", lw=2.6 if big else 1.8,
                label="measured robot path (Supervisor)")
        ax.plot(*points[0], "o", color="black", label="start", ms=9 if big else 6)
        ax.plot(*points[-1], "s", color="black", label="end", ms=9 if big else 6)
    ax.set_xlim(0, 10); ax.set_ylim(0, 8); ax.set_aspect("equal")
    if big:
        ax.set_xlabel("x (m)", fontsize=fs["label"]); ax.set_ylabel("y (m)", fontsize=fs["label"])
        ax.tick_params(labelsize=fs["ticks"])
        ax.set_title(title.split(": ", 1)[1], fontsize=fs["title"])
        ax.legend(loc="upper right", fontsize=fs["legend"], framealpha=0.95)
        fig.tight_layout(); fig.savefig(path, dpi=200, bbox_inches="tight", pad_inches=0.12)
    else:
        ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)")
        ax.set_title(title, fontsize=10); ax.legend(loc="upper right", fontsize=7)
        fig.tight_layout(); fig.savefig(path, dpi=130)
    plt.close(fig)


def check(tmp):
    from PIL import Image, ImageChops
    ok = True
    for key in TITLES:
        p = os.path.join(tmp, f"{key}_path.png")
        draw(p, TITLES[key], *scenario(key), big=False)
        a, b = Image.open(p).convert("RGB"), Image.open(os.path.join(RUN, f"{key}_path.png")).convert("RGB")
        same = a.size == b.size and ImageChops.difference(a, b).getbbox() is None
        print(f"{key}: original-style redraw {'IDENTICAL to' if same else 'DIFFERS from'} the run's image ({a.size} vs {b.size})")
        ok &= same
    return ok


def main():
    import tempfile
    with tempfile.TemporaryDirectory() as tmp:
        ok = check(tmp)
    if "--check" in sys.argv: return 0 if ok else 1
    if not ok:
        print("not writing: the house map differs from the run's, so a redraw would not show the 5 December house")
        return 1
    meta = {}
    for key, name in OUT_NAMES.items():
        draw(os.path.join(FIG, name), TITLES[key], *scenario(key), big=True)
        meta[name] = {"source_run": os.path.relpath(RUN, ROOT).replace(os.sep, "/"), "trajectory": f"{key}_trajectory.json",
                      "title_as_logged": TITLES[key], "redrawn_by": "tools/make_safety_maps.py",
                      "check": "original-style redraw pixel-identical to the run's own image"}
    json.dump(meta, open(os.path.join(FIG, "safety_maps.sources.json"), "w", encoding="utf-8"), indent=1)
    print("wrote", list(OUT_NAMES.values()))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
