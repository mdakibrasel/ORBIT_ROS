"""Report Figure 4.4: four live monitor photographs of one dashboard_live.py run, tiled 2 x 2.

    python tools/make_dashboard_figure.py [RUN_DIR [OUT_NAME]]

Each tile is a fixed crop around the monitor of a Webots Supervisor export (monitor_<state>.png, 1314 x 627) from RUN_DIR;
pixels are copied unchanged (no scaling, no retouching). Writes docs/report/figures/station_dashboard.png and, next to it,
station_dashboard.sources.json with the sha256 of every source image and of the figure.
"""
import hashlib, json, os, sys
from PIL import Image

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RUN = sys.argv[1] if len(sys.argv) > 1 else os.path.join("results_experiments", "dashboard_20261207T191957Z")
STATES = ("charging", "command", "success", "link_fault")
CROP = (380, 200, 935, 542)  # around the 0.40 x 0.25 m monitor in the straight-on view
GAP = 8
OUT = os.path.join(ROOT, "docs", "report", "figures", sys.argv[2] if len(sys.argv) > 2 else "station_dashboard.png")


def sha(p):
    with open(p, "rb") as f: return hashlib.sha256(f.read()).hexdigest()


def main():
    srcs = [os.path.join(ROOT, RUN, f"monitor_{s}.png") for s in STATES]
    tiles = [Image.open(p).convert("RGB").crop(CROP) for p in srcs]
    tw, th = tiles[0].size
    sheet = Image.new("RGB", (2 * tw + GAP, 2 * th + GAP), (255, 255, 255))
    for k, t in enumerate(tiles): sheet.paste(t, ((k % 2) * (tw + GAP), (k // 2) * (th + GAP)))
    sheet.save(OUT)
    meta = {"run": RUN.replace("\\", "/"), "crop": CROP, "layout": "2 x 2: " + ", ".join(STATES),
            "sources": {os.path.relpath(p, ROOT).replace("\\", "/"): sha(p) for p in srcs}, "figure_sha256": sha(OUT)}
    with open(os.path.splitext(OUT)[0] + ".sources.json", "w", encoding="utf-8") as f: json.dump(meta, f, indent=1)
    print(OUT, sheet.size)


if __name__ == "__main__":
    main()
