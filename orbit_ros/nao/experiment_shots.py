"""Experiment screenshots: real Webots frames at the key stages of a live task (before, during, after, failures).

Every image is exported by the Webots Supervisor (Supervisor.exportImage) from the running simulation; nothing is drawn
or edited afterwards. Each PNG has a JSON sidecar with the experiment id, task id, stage, simulation time, the measured robot
pose and the camera placement, so an image can always be traced back to the trial that produced it.

Framing rules:
  - table stages: the camera stands to the robot's right and slightly behind it, so the right (grasping) hand, the box and
    the table front are in view together; about 1.5 m away at 1.3 m height (close, not a distant overview);
  - robot stages: a front three-quarter view of the NAO about 1.8 m away, inside the robot's room;
  - a camera position is used only if the line to the subject crosses no wall (house.blocks_view) and stays inside the room;
    otherwise the mirrored side, then the Viewpoint close-up, is used.

    cam = ExperimentCamera(session, "matrix4_20261204", out_root="results_experiments/matrix4_20261204")
    cam.attach("T01_red_1to3")       # stage hook: grasp, lift, destination, room changes are captured automatically
    cam.shot("T01_red_1to3", "before", table=1)
"""
from __future__ import annotations

import json
import math
import os
import time

from . import house

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


def _safe(text):
    return "".join(c if c.isalnum() or c in "-_" else "_" for c in str(text))[:60]


class ExperimentCamera:
    def __init__(self, session, experiment_id, out_root=None, max_during=6):
        from .viewpoint import Viewpoint
        if getattr(session, "sim", None) != "webots":
            raise RuntimeError("experiment screenshots need a live Webots session")
        self.s, self.experiment_id = session, _safe(experiment_id)
        # screenshots go to the project's central folder (screenshots/04_Task_Execution/<experiment id>/) unless a caller
        # names its own folder; videos and other records stay with the experiment (results_experiments/<experiment id>/)
        self.out = (os.path.join(out_root, "screenshots") if out_root else
                    os.path.join(ROOT, "screenshots", "04_Task_Execution", self.experiment_id))
        self.record_dir = out_root or os.path.join(ROOT, "results_experiments", self.experiment_id)
        os.makedirs(self.out, exist_ok=True)
        self.vp = getattr(session, "_vp", None) or Viewpoint(session.nao)   # share the session's camera (tracking state)
        self.max_during, self.task_id, self.during = max_during, None, 0
        self.index = []

    # ---- framing ----
    def _room_bounds(self, xy):
        room = house.room_of(*xy)
        return house.ROOMS[room][1] if room else (0.0, 0.0, house.W, house.H)

    def _candidate(self, look, angle_deg, dist, height, bounds, margin=0.25):
        x0, y0, x1, y1 = bounds
        a = math.radians(angle_deg)
        px = min(x1 - margin, max(x0 + margin, look[0] + dist * math.cos(a)))
        py = min(y1 - margin, max(y0 + margin, look[1] + dist * math.sin(a)))
        reach = math.hypot(px - look[0], py - look[1])
        if reach < 0.8 or house.blocks_view(px, py, look[0], look[1]):
            return None
        return [px, py, height], reach

    def _frame(self, table=None, focus=None):
        pose = self.s._pose()
        robot = (pose["x"], pose["y"])
        if table is not None:
            item = next(it for it in house.ITEMS if it["label"] == f"table {int(table)}")
            facing = house.TABLE_FACING[int(table)]                      # robot heading when it faces this table
            target = tuple(focus) if focus else (item["x"], item["y"])
            look = [(robot[0] + target[0]) / 2, (robot[1] + target[1]) / 2, 0.42]
            span = math.hypot(target[0] - robot[0], target[1] - robot[1])
            options = [(facing - 115, 1.45 + span * 0.6, 1.3), (facing + 115, 1.45 + span * 0.6, 1.3),
                       (facing - 150, 1.6 + span * 0.6, 1.45), (facing + 150, 1.6 + span * 0.6, 1.45)]
            kind = f"table {table}"
        else:
            look = [robot[0], robot[1], 0.32]
            yaw = pose["yaw_deg"]
            options = [(yaw + 35, 1.8, 1.4), (yaw - 35, 1.8, 1.4), (yaw + 90, 1.6, 1.5), (yaw - 90, 1.6, 1.5)]
            kind = "robot"
        bounds = self._room_bounds(robot)
        best = None
        for angle, dist, height in options:
            cand = self._candidate(look, angle, dist, height, bounds)
            if cand and (best is None or cand[1] > best[1] + 0.3):      # first good one unless another is clearly less cramped
                best = (cand[0], cand[1], angle)
            if cand and cand[1] >= dist * 0.85:
                best = (cand[0], cand[1], angle); break
        if best is None:
            self.vp.closeup()
            return {"framing": "closeup_fallback", "subject": kind}
        self.vp._clear_follow()
        self.vp._aim(best[0], look)
        return {"framing": kind, "camera": [round(v, 3) for v in best[0]], "look_at": [round(v, 3) for v in look],
                "distance_m": round(best[1], 2), "bearing_deg": round(best[2] % 360, 1)}

    # ---- capture ----
    def shot(self, task_id, stage, table=None, focus=None, note=None):
        from .screenshot import capture_supervisor
        sup = self.s.nao.sup
        self.vp.hold()                              # the tracking camera must not move the shot while it is rendered
        framing = self._frame(table=table, focus=focus)
        fast = None
        try:
            mode = sup.simulationGetMode()
            if mode == sup.SIMULATION_MODE_FAST:                       # fast mode may skip rendering: render this frame
                fast = mode; sup.simulationSetMode(sup.SIMULATION_MODE_REAL_TIME)
        except Exception:
            pass
        try:
            self.vp.render(frames=6)
            stamp = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime())
            stem = f"{self.experiment_id}_{_safe(task_id)}_{len(self.index):03d}_{_safe(stage)}_{stamp}"
            path = os.path.join(self.out, stem + ".png")
            image = capture_supervisor(sup, path)
        finally:
            if fast is not None:
                sup.simulationSetMode(fast)
            self.vp.release()
        meta = {"experiment_id": self.experiment_id, "task_id": task_id, "stage": stage, "timestamp_utc": stamp,
                "simulation_time_s": round(sup.getTime(), 3), "robot_pose": self.s._pose(), "note": note,
                "table": table, "focus": focus, "image": image, **framing,
                "source": "Webots Supervisor.exportImage (unedited)"}
        with open(os.path.join(self.out, stem + ".json"), "w", encoding="utf-8") as fh:
            json.dump(meta, fh, indent=1, ensure_ascii=False, default=str)
        self.index.append({"file": stem + ".png", "task_id": task_id, "stage": stage, "note": note})
        with open(os.path.join(self.out, "index.json"), "w", encoding="utf-8") as fh:
            json.dump(self.index, fh, indent=1, ensure_ascii=False)
        return path

    def attach(self, task_id):
        """Capture the session's stage events for this task ('during' shots), at most max_during per task."""
        self.task_id, self.during = task_id, 0

        def hook(name, info):
            if self.during >= self.max_during:
                return
            self.during += 1
            note = info.get("message") or (f"room {info['room']}" if "room" in info else None)
            show = getattr(self.s, "_show", None)          # refresh the on-screen status text so it matches this moment
            if show: show()
            self.shot(self.task_id, name, table=info.get("table"), focus=info.get("focus"), note=note)
        self.s.stage_hook = hook

    def detach(self):
        self.s.stage_hook = None

    # ---- video (Supervisor.movieStartRecording: the Webots 3D view, encoded by the ffmpeg bundled with Webots) ----
    VIDEO_SIZE = (1280, 720)

    def start_video(self, task_id, quality=85):
        """Record the main 3D view while the task runs. -> path, or None when recording could not start. The file is
        the unedited Webots recording, including failures; stop_video() waits for the encoder."""
        sup = self.s.nao.sup
        if getattr(self, "_video", None) or not hasattr(sup, "movieStartRecording"):
            return None
        vdir = os.path.join(self.record_dir, "videos"); os.makedirs(vdir, exist_ok=True)
        stamp = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime())
        path = os.path.abspath(os.path.join(vdir, f"{self.experiment_id}_{_safe(task_id)}_{stamp}.mp4"))
        w, h = self.VIDEO_SIZE
        sup.movieStartRecording(path, w, h, 0, quality, 1, False)
        self._video = {"path": path, "task_id": task_id, "sim_start_s": round(sup.getTime(), 3), "timestamp_utc": stamp}
        return path

    def stop_video(self, status=None, timeout_s=120.0):
        """Stop the recording, step until Webots reports the movie written (or failed). -> metadata dict or None."""
        video = getattr(self, "_video", None)
        if not video:
            return None
        self._video = None
        sup = self.s.nao.sup
        sup.movieStopRecording()
        t0 = time.monotonic(); ok = False
        while time.monotonic() - t0 < timeout_s:
            self.s.nao.step()
            if sup.movieIsReady():
                ok = not sup.movieFailed(); break
        meta = {**video, "status_of_task": status, "sim_end_s": round(sup.getTime(), 3), "written": ok,
                "bytes": os.path.getsize(video["path"]) if os.path.exists(video["path"]) else 0,
                "source": "Webots Supervisor.movieStartRecording (unedited)"}
        with open(os.path.splitext(video["path"])[0] + ".json", "w", encoding="utf-8") as fh:
            json.dump(meta, fh, indent=1, default=str)
        return meta
