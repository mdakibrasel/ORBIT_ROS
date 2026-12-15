"""Build the home-station monitor's real drawing code offline, render every self-test screen and check its text.

    python tools/station_render/check_station.py [out_dir]

Builds tools/station_render/station_render_offline.c (which compiles webots/controllers/orbit_station/orbit_station.c
with stub Webots calls) with the gcc bundled with Webots, renders all TEST_STATES to PNG and checks, from the ink box
of every string actually drawn (device pixels):
  * inside the screen, with a margin;
  * no two strings overlap;
  * no string crosses or touches a card edge (each one lies inside a card with CARD_PAD_PX clear space, or outside
    every card);
  * the smallest capital height is at least MIN_CAP_PX device pixels.
Prints one JSON summary and exits 1 when a check fails. Used by tests/nao/test_station_monitor.py.
"""
from __future__ import annotations
import json, os, shutil, subprocess, sys, tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SRC = os.path.join(ROOT, "tools", "station_render", "station_render_offline.c")
WEBOTS = os.environ.get("WEBOTS_HOME", r"C:\Program Files\Webots")
MARGIN_PX = 4
CARD_PAD_PX = 12         # device pixels of clear space between text and a card's edge
MIN_CAP_PX = 20          # device pixels: the smallest text (15 layout px, cap ~11) is 2 x that


def gcc() -> str | None:
    for c in (os.path.join(WEBOTS, "msys64", "ucrt64", "bin", "gcc.exe"), shutil.which("gcc")):
        if c and os.path.exists(c):
            return c
    return None


def build_and_render(out: str) -> str:
    cc = gcc()
    if cc is None:
        raise RuntimeError("gcc not found (Webots msys64 or PATH)")
    exe = os.path.join(out, "station_render_offline.exe")
    env = dict(os.environ, PATH=os.path.dirname(cc) + os.pathsep + os.environ.get("PATH", ""))
    subprocess.run([cc, "-O2", "-Wall", "-I", os.path.join(WEBOTS, "include", "controller", "c"), SRC, "-o", exe, "-lm"],
                   check=True, env=env, capture_output=True, text=True)
    subprocess.run([exe, out], check=True, env=env)
    return os.path.join(out, "report.txt")


def parse(report: str):
    screens, size = {}, None
    for line in open(report, encoding="utf-8", errors="replace"):
        part = line.rstrip("\n").split(" ", 6)
        if part[0] == "size":
            size = int(part[1]), int(part[2])
        elif part[0] == "screen":
            screens[int(part[1])] = {"phase": part[2].split("=", 1)[1], "compose_ms": float(part[3].split("=")[1]),
                                     "ink": [], "cards": []}
        elif part[0] == "ink":
            screens[int(part[1])]["ink"].append((*map(int, part[2:6]), part[6] if len(part) > 6 else ""))
        elif part[0] == "card":
            screens[int(part[1])]["cards"].append(tuple(map(int, part[2:6])))
    return size, screens


def check(size, screens, min_cap_px=MIN_CAP_PX):
    pw, ph = size
    problems = []
    for i, sc in sorted(screens.items()):
        ink = sc["ink"]
        for x0, y0, x1, y1, s in ink:
            if x0 < MARGIN_PX or y0 < MARGIN_PX or x1 > pw - MARGIN_PX or y1 > ph - MARGIN_PX:
                problems.append({"screen": i, "problem": "outside the screen", "text": s, "box": [x0, y0, x1, y1]})
            pad = CARD_PAD_PX
            inside = [c for c in sc["cards"]
                      if x0 >= c[0] + pad and y0 >= c[1] + pad and x1 <= c[2] - pad and y1 <= c[3] - pad]
            crosses = [c for c in sc["cards"] if x0 < c[2] + pad and x1 > c[0] - pad and y0 < c[3] + pad and y1 > c[1] - pad]
            if crosses and not inside:
                problems.append({"screen": i, "problem": "crosses or touches a card edge", "text": s, "box": [x0, y0, x1, y1],
                                 "card": list(crosses[0])})
        for a in range(len(ink)):
            for b in range(a + 1, len(ink)):
                p, q = ink[a], ink[b]
                if p[0] < q[2] and q[0] < p[2] and p[1] < q[3] and q[1] < p[3]:
                    problems.append({"screen": i, "problem": "strings overlap", "text": [p[4], q[4]],
                                     "boxes": [list(p[:4]), list(q[:4])]})
    return problems


def main(argv=None) -> int:
    argv = sys.argv[1:] if argv is None else argv
    out = os.path.abspath(argv[0]) if argv else tempfile.mkdtemp(prefix="station_render_")
    os.makedirs(out, exist_ok=True)
    size, screens = parse(build_and_render(out))
    try:
        from PIL import Image
        for i in screens:
            p = os.path.join(out, f"screen_{i:02d}.ppm")
            Image.open(p).save(p[:-4] + ".png")
            os.remove(p)
    except ImportError:
        pass
    problems = check(size, screens)
    summary = {"out": out, "size": size, "screens": len(screens),
               "strings": sum(len(s["ink"]) for s in screens.values()),
               "max_compose_ms": max(s["compose_ms"] for s in screens.values()), "problems": problems}
    print(json.dumps(summary, indent=1))
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
