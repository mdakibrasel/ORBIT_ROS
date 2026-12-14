"""Live before/after evidence for the 3D-view overlays (NAO camera windows and their labels) and the television screen.

  --phase before   overlay layout as found in the world's .wbproj; the head cameras switched off between pictures as the
                   session did before (their overlays then show a frozen frame); the world as loaded (TV controller as set there)
  --phase after    the current session code (head cameras kept live for their overlays, direction labels) and world

Supervisor.exportImage renders the 3D scene only: Webots draws the device overlay windows in its GUI on top of it, so the
overlays are recorded with a capture of the Webots window itself (window_*.png, the screen pixels of the Webots main window).
Screenshots (Supervisor.exportImage, unedited) of the whole 3D view while NAO stands and while it turns, and a close-up burst
of the television: one screenshot per 20 ms simulation step for 1 s. From the burst it measures how often the TV picture
changes (frame changes per second) and how much it changes per change, on the screen region.

    python tools/live/overlay_tv_live.py --phase before|after

Writes results_experiments/overlay_tv_<phase>_<stamp>/{summary.json, *.png}.
"""
import argparse, json, math, os, sys, time
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT)

TV_VIEW = {"position": [2.8, 2.55, 0.85], "orientation": [0.0, 0.0, 1.0, math.pi / 2]}   # 1.65 m in front of the screen
BURST_STEPS = 50


def grab_window(path):
    """The Webots main window as shown on screen (overlays included). None when no visible Webots window is found."""
    import ctypes
    from ctypes import wintypes
    from PIL import ImageGrab
    user32 = ctypes.windll.user32
    try: user32.SetProcessDPIAware()
    except Exception: pass
    found = []
    @ctypes.WINFUNCTYPE(ctypes.c_bool, wintypes.HWND, wintypes.LPARAM)
    def each(hwnd, _):
        n = user32.GetWindowTextLengthW(hwnd)
        if n and user32.IsWindowVisible(hwnd):
            buf = ctypes.create_unicode_buffer(n + 1); user32.GetWindowTextW(hwnd, buf, n + 1)
            if "Webots" in buf.value and "orbit_house" in buf.value: found.append(hwnd)
        return True
    user32.EnumWindows(each, 0)
    if not found: return None
    hwnd = found[0]
    if user32.IsIconic(hwnd): user32.ShowWindow(hwnd, 9)               # only un-minimise; keep a maximised window maximised
    user32.SetForegroundWindow(hwnd); time.sleep(0.6)
    r = wintypes.RECT(); user32.GetWindowRect(hwnd, ctypes.byref(r))
    ImageGrab.grab(bbox=(r.left, r.top, r.right, r.bottom), all_screens=True).save(path)
    return path


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--phase", choices=("before", "after"), required=True)
    a = ap.parse_args()
    stamp = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime())
    out = os.path.join(ROOT, "results_experiments", f"overlay_tv_{a.phase}_{stamp}")
    os.makedirs(out, exist_ok=True)
    from PIL import Image, ImageChops, ImageStat
    from orbit_ros.nao.humanoid import HumanoidSession
    from orbit_ros.nao.screenshot import capture_supervisor
    s = HumanoidSession(sim="webots", log_dir=False)
    s.load_scene("living_room")
    nao, sup = s.nao, s.nao.sup
    if a.phase == "before":
        for cam, _ in getattr(nao, "_overlay_cams", {}).values(): cam.disable()
        nao._overlay_cams = {}
    for k in range(4): sup.setLabel(nao.OVERLAY_LABEL_ID + (k % 2) + 10 * (k // 2), "", 0, 0, 0.01, 0, 1.0, "Arial")
    if a.phase == "after": nao._overlay_labels()
    with open(os.path.join(ROOT, "webots", "worlds", ".orbit_house.wbproj"), encoding="utf-8") as fh:
        layout = [l.split(": ", 1)[1].strip() for l in fh if l.startswith("renderingDevicePerspectives")]
    tv = sup.getFromDef("TV") or next((n for n in (sup.getRoot().getField("children").getMFNode(i)
                                                   for i in range(sup.getRoot().getField("children").getCount()))
                                       if n.getField("name") and n.getField("name").getSFString() == "television_6"), None)
    tv_controller = tv.getField("controller").getSFString() if tv else None
    tv_size = [tv.getField(k).getSFInt32() for k in ("displayWidth", "displayHeight")] if tv else None
    shots = {}
    nao.step(150)                                                     # 3 s: tracking camera settled
    shots["scene_standing"] = os.path.join(out, f"overlay_{a.phase}_scene_standing.png")
    capture_supervisor(sup, shots["scene_standing"])
    shots["window_standing"] = grab_window(os.path.join(out, f"window_{a.phase}_standing.png"))
    r = s.robot_call("turn", {"direction": "left", "degrees": 60})
    shots["scene_after_turn"] = os.path.join(out, f"overlay_{a.phase}_scene_after_turn.png")
    capture_supervisor(sup, shots["scene_after_turn"])
    shots["window_after_turn"] = grab_window(os.path.join(out, f"window_{a.phase}_after_turn.png"))
    r2 = s.robot_call("walk_forward", {"steps": 2})
    shots["scene_after_walk"] = os.path.join(out, f"overlay_{a.phase}_scene_after_walk.png")
    capture_supervisor(sup, shots["scene_after_walk"])
    # television close-up
    vp = s._vp
    if vp is not None: vp.hold()
    node = sup.getFromDef("ORBIT_VIEW") or vp._vp
    node.getField("position").setSFVec3f(TV_VIEW["position"]); node.getField("orientation").setSFRotation(TV_VIEW["orientation"])
    nao.step(25)
    burst = []
    for k in range(BURST_STEPS):
        path = os.path.join(out, f"tv_{a.phase}_burst_{k:02d}.png")
        capture_supervisor(sup, path); burst.append(path); nao.step(1)
    if vp is not None: vp.release()
    imgs = [Image.open(p).convert("L") for p in burst]
    w, h = imgs[0].size
    box = (int(w * 0.30), int(h * 0.25), int(w * 0.70), int(h * 0.70))     # the screen fills the centre of the close-up
    diffs = [ImageStat.Stat(ImageChops.difference(imgs[k].crop(box), imgs[k - 1].crop(box))).mean[0] for k in range(1, len(imgs))]
    changes = [d for d in diffs if d > 0.5]
    dt = nao.dt / 1000.0
    summary = {"phase": a.phase, "started_utc": stamp, "overlay_layout_wbproj": layout,
               "head_cameras_live": {n: c.getSamplingPeriod() for n, (c, _) in getattr(nao, "_overlay_cams", {}).items()},
               "television": {"controller": tv_controller, "display_px": tv_size,
                              "burst_s": round(BURST_STEPS * dt, 2), "picture_changes": len(changes),
                              "picture_changes_per_s": round(len(changes) / ((BURST_STEPS - 1) * dt), 1),
                              "mean_change_when_changing": round(sum(changes) / len(changes), 2) if changes else 0.0},
               "turn": r.get("status"), "walk": r2.get("status"),
               "screenshots": {k: os.path.basename(v) if v else None for k, v in shots.items()},
               "tv_closeup": os.path.basename(burst[0])}
    for p in burst[1:]:
        if p != burst[len(burst) // 2]: os.remove(p)                  # keep the first and the middle frame of the burst
    with open(os.path.join(out, "summary.json"), "w", encoding="utf-8") as fh:
        json.dump(summary, fh, indent=1)
    print(json.dumps(summary["television"]), summary["head_cameras_live"], flush=True)
    print("->", out)


if __name__ == "__main__":
    main()
