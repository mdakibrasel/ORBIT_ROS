"""Take the clean house renders with the Webots device overlays hidden, then put everything back.

    .venv/Scripts/python.exe tools/live/house_renders_cycle.py --run [--tag thesis]

The camera and display insets are a Webots GUI setting in webots/worlds/.orbit_house.wbproj, read only when Webots
starts. This script stops this project's Webots, backs the file up to results_live/queue_20261208/, hides the insets,
starts Webots, runs house_renders_live.py, stops Webots, restores the file byte for byte and starts Webots again. The
file is restored and Webots restarted also when the renders fail. Run it only as a queue job (tools/live/run_queue.py):
it stops Webots, so nothing else may use the robot. Without --run it prints this text and does nothing.
"""
import os, re, subprocess, sys, time
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT)
PROJECT_FILE = os.path.join(ROOT, "webots", "worlds", ".orbit_house.wbproj")
BACKUPS = os.path.join(ROOT, "results_live", "queue_20261208")


def hide_overlays(data):
    """(.wbproj bytes with every shown device overlay hidden, number of overlays changed)."""
    return re.subn(rb"(?m)^(renderingDevicePerspectives: [^;\r\n]*);1;", rb"\1;0;", data)


def main(argv):
    if "--run" not in argv:
        print(__doc__); return 2
    tag = argv[argv.index("--tag") + 1] if "--tag" in argv else "thesis"
    import orbit_webots
    with open(PROJECT_FILE, "rb") as f: original = f.read()
    hidden, changed = hide_overlays(original)
    backup = os.path.join(BACKUPS, time.strftime("orbit_house.wbproj.before_renders_%Y%m%dT%H%M%SZ", time.gmtime()))
    with open(backup, "xb") as f: f.write(original)
    print("backup", backup, "overlays hidden:", changed, flush=True)
    code = 1
    try:
        print(orbit_webots.stop(), flush=True)
        with open(PROJECT_FILE, "wb") as f: f.write(hidden)
        print(orbit_webots.start(minimize=True), flush=True)
        time.sleep(20)
        code = subprocess.run([sys.executable, os.path.join(ROOT, "tools", "live", "house_renders_live.py"), "--tag", tag],
                              cwd=ROOT).returncode
    finally:
        print(orbit_webots.stop(), flush=True)
        with open(PROJECT_FILE, "wb") as f: f.write(original)
        with open(PROJECT_FILE, "rb") as f: print("project file restored:", f.read() == original, flush=True)
        print(orbit_webots.start(minimize=True), flush=True)
    return code


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
