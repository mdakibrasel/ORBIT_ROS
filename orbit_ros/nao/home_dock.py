"""NAO home dock: battery, charging lights, idle time and the automatic return to the home station.

The NAO model in Webots has no battery and the station has no electrical contact, so both are modelled here, driven only
by what the simulation measures:
  - the charge drains with simulated time, faster while a command moves the robot than while it stands;
  - the robot charges only while its measured pose is on the station's parking ring (within DOCK_RADIUS_M of the ring
    centre, facing within DOCK_YAW_DEG of the station heading, upright). Charging slows above 90 % like a real charger's
    constant-voltage phase, and stops at 100 % (state "full").
The charging lights therefore follow the real docked state and the integrated charge, not a timer: lift the robot off the
ring (or let a command walk it away) and charging stops on the next slice.

Between commands the simulation is otherwise frozen (an extern controller only advances time when it steps), so an idle
loop steps Webots in short slices while no command is running: the lights animate, the charge changes, and after
IDLE_RETURN_S seconds without a command an undocked robot walks back to the station by itself (guarded path, never
teleported). The walk home goes in short legs: a command that arrives meanwhile takes over after the current stride.

Lights (only while the robot is idle on the dock; the command, idle and error lights are left exactly as they were):
  charging  chest breathing green (2.4 s), eyes breathing soft cyan in step, ears a flowing pulse (left then right), feet
            showing the charge level from red (empty) to green (full)
  full      chest, eyes, ears and feet steady: green chest and feet, soft white-green eyes, ears fully on
Every change of colour is a crossfade (time constant ~0.25 s), also between charging and full. The lights the dock
display found are restored before a command starts, so a command still shows the usual working lights.
"""
import colorsys, math, threading, time

from . import house

DOCK_RADIUS_M, DOCK_YAW_DEG = 0.08, 15.0
ACTIVE_DRAIN_PER_S = 0.05        # % per simulated second while a command moves the robot (~33 min of walking from full)
IDLE_DRAIN_PER_S = 0.01          # % per simulated second standing undocked
CHARGE_PER_S = 0.4               # % per simulated second on the dock below 90 % (bench charger, shortened for the simulation)
TAPER_FROM, TAPER_FLOOR = 90.0, 0.15
FULL_AT = 99.95
SLICE_STEPS = 3                  # simulation steps per idle slice (60 ms)
BREATH_S = 2.4
FADE = 0.25                      # crossfade share per slice


def charge_rate(level):
    """% per simulated second while docked: constant below TAPER_FROM, then falling linearly to TAPER_FLOOR of it."""
    if level >= FULL_AT: return 0.0
    if level < TAPER_FROM: return CHARGE_PER_S
    return CHARGE_PER_S * max(TAPER_FLOOR, (100.0 - level) / (100.0 - TAPER_FROM))


def integrate(level, dt, docked, active):
    """Charge after dt simulated seconds (small steps, so the taper is followed). Charging depends only on the measured
    docked state: a robot that has received a command but not yet left the ring is still charging."""
    while dt > 1e-9:
        h = min(dt, 0.5)
        if docked: level = min(100.0, level + charge_rate(level) * h)
        else: level = max(0.0, level - (ACTIVE_DRAIN_PER_S if active else IDLE_DRAIN_PER_S) * h)
        dt -= h
    return level


def time_to_full(level):
    """Simulated seconds until FULL_AT on the dock, from the same charge model (None when already full)."""
    if level >= FULL_AT: return None
    t = 0.0
    while level < FULL_AT and t < 36000:
        level = min(100.0, level + charge_rate(level) * 1.0); t += 1.0
    return t


# the tools the station monitor lists first when idle (only those the server really offers are shown)
FEATURED_TOOLS = ("go_to_room", "go_to_table", "go_to_object", "transfer_chocolate_box", "clean_room", "clean_house",
                  "patrol_rooms", "tour_house", "go_to_station", "look", "detect_objects", "describe_view", "dock_status",
                  "run_plan", "stop_robot")


def _clean(v):
    """One customData value: printable ASCII only, no field separator."""
    return "".join(c if 32 <= ord(c) < 127 and c != "|" else ("/" if c == "|" else " ") for c in str(v)).strip()


RESULT_MSG_MAX = 159          # the station's rmsg buffer (char rmsg[160] in orbit_station.c)


def _shorten(text, n):
    """At most n characters; a cut text ends with "..." so the monitor never shows a word cut off with no sign (live
    2026-12-08: a rejection message cut at 120 characters ended in "...blue chocolate box/bookshel")."""
    return text if len(text) <= n else text[:n - 3].rstrip() + "..."


def _args_text(args):
    if not isinstance(args, dict): return ""
    return ", ".join(f"{k}={v}" for k, v in args.items() if v is not None and not isinstance(v, (dict, list)))[:80]


def _rgb(c): return ((c >> 16) & 255, (c >> 8) & 255, c & 255)
def _int(r, g, b): return (int(round(r)) << 16) | (int(round(g)) << 8) | int(round(b))


class HomeDock:
    IDLE_RETURN_S = 20.0
    QUICK_TOOLS = {"stop_robot", "motion_stop_status", "get_pose", "dock_status", "clean_status", "get_status", "get_task_status"}

    def __init__(self, session, auto_return=True, idle_return_s=None, start_level=80.0):
        self.s = session
        self.auto_return = auto_return
        self.idle_return_s = self.IDLE_RETURN_S if idle_return_s is None else idle_return_s
        self.level = float(start_level)
        self.state = "undocked"                   # undocked | charging | full
        self.lock = threading.RLock()             # held while the idle loop steps the simulation
        self._flight = threading.Lock()
        self.in_flight = 0
        self.preempt = False
        self.last_activity = time.monotonic()
        self._last_t = None
        self._snapshot = None                     # the lights found when the dock display took over
        self._shown = {}
        self.events = []                          # (sim time, event) for the live test
        self.auto_returns = 0
        self.error = None
        self._stop = threading.Event()
        self._thread = None
        self.task = None                          # the moving command in progress (station display)
        self._depth = 0                           # moving calls open now: the MCP wrapper, the session call and any call
                                                  # nested in them (the scene load a first command does); only the
                                                  # outermost one names the task and ends it
        self.task_result = None                   # status of the last finished command, until the robot docks again
        self.returning = False                    # the automatic walk home is running
        self._station = None                      # customData field of DEF ORBIT_STATION (None: not looked up yet)
        self._published = None
        self._observing = False
        # station dashboard (all measured or taken from the real call and its result; see publish)
        self.cmd_args = ""                        # arguments of the command in progress, as text
        self.cmd_t0 = None                        # simulated time the command started
        self._m0 = 0                              # session motion count at the start (motions done by this command)
        self._tgt0 = None                         # navigation target object present before the command (not its own)
        self._dist0 = None                        # (target object, straight-line distance when first seen)
        self._xy = None                           # last measured robot position
        self.result_tool = self.result_args = self.result_msg = ""
        self.result_dur = None                    # simulated seconds the last command took
        self.last_cmd = ""                        # "tool: status" of the last command of any kind (not the quick reads)
        self._port = None

    # ---- measured state ------------------------------------------------------------------------------------------------
    def _now(self):
        get = getattr(getattr(self.s.nao, "sup", None), "getTime", None)
        return get() if get is not None else None

    def docked(self):
        x, y, yaw, fallen = self.s.nao.pose()
        self.fallen = bool(fallen)
        self._xy = (x, y)
        px, py = house.HOME_STATION["park"]
        err =(yaw - house.HOME_STATION["yaw"] + 180.0) % 360.0 - 180.0
        return (not fallen) and math.hypot(x - px, y - py) <= DOCK_RADIUS_M and abs(err) <= DOCK_YAW_DEG

    def account(self, active):
        """Integrate the charge up to the current simulated time and update the state."""
        t = self._now()
        if t is None: return
        docked = self.docked()
        if self._last_t is not None and t > self._last_t:
            self.level = integrate(self.level, t - self._last_t, docked, active)
        self._last_t = t
        new = ("full" if self.level >= FULL_AT else "charging") if docked else "undocked"
        if new != self.state:
            why = f" (left the ring: {self.task})" if new == "undocked" and self.task else ""
            self.events.append((round(t, 2), f"{self.state} -> {new} at {self.level:.1f} %{why}"))
            self.s._log({"event": "dock_state", "from": self.state, "to": new, "battery_pct": round(self.level, 2), "sim_t": round(t, 2)})
            self.state = new
            if new != "undocked": self.task_result = None
            self._hud()
        self.publish()

    # ---- station (ring + monitor, webots/controllers/orbit_station) ------------------------------------------------------
    def phase(self):
        """What the station shows, derived from the measured docked state and the command in progress. A fallen robot or
        a fault in the dock loop shows as "error" (red ring), whatever else is going on."""
        if getattr(self, "fallen", False) or self.error: return "error"
        if self.state in ("charging", "full"):
            return "task_received" if self.task else self.state
        if self.task: return "deployed"
        if self.returning: return "returning"
        if self.task_result: return "task_done"
        return "standby"

    def _tool_names(self):
        names = getattr(self.s, "mcp_tool_names", None)      # set by the MCP server: exactly what tools/list offers
        if names: return list(names), "mcp"
        try: return [getattr(t, "name", t) for t in self.s.robot_tools()], "session"
        except Exception: return [], ""

    def _progress(self):
        """(fraction 0..1 or None, label) measured for the command in progress: the plan's finished steps, else the share
        of the straight-line distance to this command's navigation target already closed, else the cleaning coverage."""
        d = getattr(self.s, "_dbg", None) or {}
        plan = d.get("plan") or []
        if plan:
            n = len(plan); done = sum(p.get("state") in ("done", "failed", "not run") for p in plan)
            cur = next((p for p in plan if p.get("state") == "running"), None)
            return done / n, f"plan step {min(done + 1, n)} of {n}" + (f": {cur.get('do')}" if cur else "")
        tgt = d.get("target")
        if tgt and tgt is not self._tgt0 and self._xy is not None:
            rem = math.hypot(tgt["x"] - self._xy[0], tgt["y"] - self._xy[1])
            if self._dist0 is None or self._dist0[0] is not tgt: self._dist0 = (tgt, max(rem, 0.05))
            return max(0.0, min(1.0, 1.0 - rem / self._dist0[1])), f"to {tgt.get('label')}: {rem:.1f} m left"
        cl = getattr(self.s, "cleaning", None) or {}
        if cl.get("active"): return None, f"cleaning: {cl.get('cells', 0)} cells covered"
        return None, ""

    def _fields(self):
        """The dashboard fields after the five classic ones, as key=value (empty values are left out)."""
        from . import regression
        t = self._now()
        names, src = self._tool_names()
        featured = [n for n in FEATURED_TOOLS if n in names]
        if self._port is None:
            try:
                from orbit_ros import ports
                self._port = ports.parse(ports.resolve()["url"])[1] or ""
            except Exception:
                self._port = ""
        run = regression.cached()
        kv = {"hb": None if t is None else int(t), "port": self._port, "nt": len(names) or None, "src": src,
              "tl": ",".join(featured), "room": (house.room_of(*self._xy) if self._xy else None) or "", "last": self.last_cmd,
              "reg": regression.summary(run) or "no full test run found", "regt": regression.when(run)}
        if self.task:
            prog, label = self._progress()
            kv.update(args=self.cmd_args, t0=None if self.cmd_t0 is None else f"{self.cmd_t0:.1f}",
                      prog=None if prog is None else f"{prog:.3f}", pl=label,
                      mo=max(0, int(getattr(self.s, "motions", 0) or 0) - self._m0))
        if self.result_tool:
            kv.update(rtool=self.result_tool, rargs=self.result_args, rmsg=self.result_msg,
                      rdur=None if self.result_dur is None else f"{self.result_dur:.1f}",
                      regtool=regression.for_tool(run, self.result_tool, names) or f"no test names {self.result_tool}")
        if self.phase() == "error":
            kv["ek"] = "fallen" if getattr(self, "fallen", False) else "service"
        return [f"{k}={_clean(v)}" for k, v in kv.items() if v not in (None, "")]

    def publish(self, phase=None):
        """Write the station state into its customData (only when it changed):
            phase|battery|seconds_to_full|task|result|key=value|key=value...
        The keys (orbit_station.c reads them): hb heartbeat (simulated s), port, nt tool count, src (mcp: the MCP
        server's tool list), tl featured tool names, room, last (last command and status), reg/regt latest full test run,
        and while a command runs args, t0 (start, simulated s), prog (0..1, only when measured), pl (progress text),
        mo (motions); after it rtool, rargs, rmsg (the result's own message), rdur (simulated s), regtool (tests naming
        the tool); ek error kind (fallen | service). Every value comes from the session, the call or a test report.
        The same state also goes to logs/live/status.json for the monitoring dashboard (live_status.write_status)."""
        self._write_live_status(phase)
        if self._station is False: return
        try:
            if self._station is None:
                sup = getattr(self.s.nao, "sup", None)
                node = sup.getFromDef("ORBIT_STATION") if sup is not None and hasattr(sup, "getFromDef") else None
                self._station = node.getField("customData") if node is not None else False
                if self._station is False: return
            eta = time_to_full(self.level) if self.state == "charging" else None
            ph = phase or self.phase()
            text = "|".join([ph, f"{self.level:.1f}", "" if eta is None else str(int(round(eta / 5.0) * 5)),
                             _clean(self.task or "")[:40],
                             _clean(("robot fallen" if getattr(self, "fallen", False) else self.error or "") if ph == "error"
                                    else self.task_result or "")[:60]] + self._fields())
            if text != self._published:
                self._station.setSFString(text); self._published = text
        except Exception:
            self._station = False                 # display only: never let the station stop the dock

    def _write_live_status(self, phase=None):
        """Structured copy of the station state for orbit_dashboard.py (display only: never raises)."""
        try:
            from orbit_ros import live_status
            if not live_status.enabled(): return
            now = time.monotonic()
            key = (phase or self.phase(), self.task, self.result_tool, self.task_result, self.last_cmd)
            if now - getattr(self, "_live_t", 0.0) < 0.4 and key == getattr(self, "_live_key", None):
                return                                                  # at most ~2 writes/s, but never drop a change
            self._live_t, self._live_key = now, key
            fields = {}
            for item in self._fields():
                k, _, v = item.partition("=")
                fields[k] = v
            s = self.s
            carry = getattr(s, "_carry_state", None)
            eta = time_to_full(self.level) if self.state == "charging" else None
            live_status.write_status({
                "phase": phase or self.phase(), "dock_state": self.state, "battery_pct": round(self.level, 1),
                "seconds_to_full": None if eta is None else int(round(eta)), "docked": self.state in ("charging", "full"),
                "task": self.task, "task_result": self.task_result, "error": self.error,
                "fallen": bool(getattr(self, "fallen", False)), "returning": bool(self.returning),
                "in_flight": int(self.in_flight), "sim_time_s": self._now(),
                "xy": None if self._xy is None else [round(self._xy[0], 3), round(self._xy[1], 3)],
                "room": fields.get("room"), "motions_total": int(getattr(s, "motions", 0) or 0),
                "carrying": None if carry is None else {"colour": carry.get("colour"), "from_table": carry.get("from_table")},
                "stopped": bool(getattr(s, "stopped", False)), "scene": getattr(s, "scene", None),
                "posture": getattr(s, "posture", None), "connection_state": getattr(s, "connection_state", None),
                "port": fields.get("port"), "tool_count": fields.get("nt"), "tool_source": fields.get("src"),
                "last_command": fields.get("last"),
                "command": None if not self.task else {"tool": self.task, "args": fields.get("args"),
                                                        "started_sim_s": fields.get("t0"), "progress": fields.get("prog"),
                                                        "progress_label": fields.get("pl"), "motions": fields.get("mo")},
                "result": None if not self.result_tool else {"tool": self.result_tool, "args": self.result_args,
                                                             "status": self.task_result, "message": self.result_msg,
                                                             "duration_sim_s": None if self.result_dur is None
                                                             else round(self.result_dur, 2)},
                "auto_returns": self.auto_returns,
            })
        except Exception as exc:                     # display only, but say once why the dashboard gets no status
            if not getattr(self, "_live_err", False):
                self._live_err = True
                import sys
                print(f"[live_status] dock status not written: {type(exc).__name__}: {exc}", file=sys.stderr, flush=True)

    def on_step(self):
        """Called by WebotsNao.step: keeps the battery and the docked state measured while a command or the walk home
        runs (every 0.25 s of simulated time), so charging stops when the robot physically leaves the ring."""
        if self._observing or not (self.in_flight or self.returning): return
        t = self._now()
        if t is None or (self._last_t is not None and t - self._last_t < 0.25): return
        self._observing = True
        try: self.account(active=True)
        except Exception: pass
        finally: self._observing = False

    def _hud(self):
        """The on-screen status line describes the dock state while the robot is idle (display only)."""
        if self.in_flight: return
        try:
            words = {"charging": f"docked, charging: battery {self.level:.0f} %", "full": "docked, fully charged: battery 100 %",
                     "undocked": f"idle, off the station: battery {self.level:.0f} %"}[self.state]
            self.s._dbg["task"] = {"tool": "home dock", "args": {}, "status": self.state, "message": words}
            self.s._show()
        except Exception:
            pass

    def status(self):
        x, y, yaw, fallen = self.s.nao.pose()
        px, py = house.HOME_STATION["park"]
        return {"state": self.state, "battery_pct": round(self.level, 1), "docked": self.docked(),
                "offset_m": round(math.hypot(x - px, y - py), 3), "auto_return": self.auto_return,
                "idle_s": round(time.monotonic() - self.last_activity, 1), "auto_returns": self.auto_returns,
                "station": {"x": px, "y": py, "yaw_deg": house.HOME_STATION["yaw"]}, "error": self.error}

    # ---- lights ---------------------------------------------------------------------------------------------------------
    def _targets(self, t):
        from .humanoid import LED_NAMES
        if self.state == "charging":
            b = 0.5 - 0.5 * math.cos(2 * math.pi * t / BREATH_S)
            hue = max(0.0, min(1.0, self.level / 100.0)) / 3.0                     # red (empty) .. green (full)
            feet = _int(*(255 * v for v in colorsys.hsv_to_rgb(hue, 1.0, 1.0)))
            out = {"ChestBoard/Led": _int(0, 60 + 195 * b, 20 * b), "Face/Led/Left": _int(0, 70 + 120 * b, 90 + 140 * b),
                   "LFoot/Led": feet, "RFoot/Led": feet}
            out["Face/Led/Right"] = out["Face/Led/Left"]
            for k, name in enumerate(("Ears/Led/Left", "Ears/Led/Right")):          # flowing: right half a cycle later
                out[name] = 40 + 215 * (0.5 - 0.5 * math.cos(2 * math.pi * (t / BREATH_S - 0.5 * k)))
        else:                                                                       # full
            out = {"ChestBoard/Led": 0x00FF00, "Face/Led/Left": 0x90FFB0, "Face/Led/Right": 0x90FFB0,
                   "LFoot/Led": 0x00FF00, "RFoot/Led": 0x00FF00, "Ears/Led/Left": 255, "Ears/Led/Right": 255}
        return {k: v for k, v in out.items() if k in LED_NAMES}

    def _render(self):
        nao = self.s.nao
        sup = getattr(nao, "sup", None)
        if self.state == "undocked":
            self._restore(); return
        if self._snapshot is None:
            self._snapshot = {name: nao.get_led(name) for name in self._targets(0.0)}
            self._shown = {k: (_rgb(v) if not k.startswith("Ears") else float(v)) for k, v in self._snapshot.items()
                           if v is not None}
        modes = nao._ear_modes() if hasattr(nao, "_ear_modes") else {}
        for name, want in self._targets(self._now() or 0.0).items():
            led = sup.getDevice(name) if sup is not None else None
            if name.startswith("Ears"):
                cur = self._shown.get(name, float(want)); cur += (want - cur) * FADE; self._shown[name] = cur
                mode = modes.get(name, (None, "pulse", 1))[1]
                value = int(cur) if mode == "pulse" else _int(0, 0, cur) if mode == "rgb" else 1
            else:
                cur = self._shown.get(name, _rgb(want)); tgt = _rgb(want)
                cur = tuple(c + (w - c) * FADE for c, w in zip(cur, tgt)); self._shown[name] = cur
                value = _int(*cur)
            if led is not None: led.set(value)
            elif sup is None: nao.set_led(name, value)

    def _restore(self):
        if self._snapshot is None: return
        snap, self._snapshot, self._shown = self._snapshot, None, {}
        for name, value in snap.items():
            if value is not None: self.s.nao.set_led(name, value)

    # ---- command hooks (HumanoidSession.robot_call) ---------------------------------------------------------------------
    def before_call(self, tool, moves, args=None):
        with self._flight: self.in_flight += 1
        self.preempt = True
        if tool in self.QUICK_TOOLS:
            return (False, None, None)
        if moves:
            with self._flight: self._depth += 1
        with self.lock:                          # waits for the idle slice (or the walk-home leg) in progress to end
            try:
                self.account(active=False)
                if moves:
                    self._restore()
                    if self.task is None:        # outermost call (the MCP wrapper and the session call nest)
                        self.cmd_t0 = self._now(); self._m0 = int(getattr(self.s, "motions", 0) or 0)
                        self._tgt0 = (getattr(self.s, "_dbg", None) or {}).get("target"); self._dist0 = None
                        self.cmd_args = ""
                        self.task = tool
                        if args: self.cmd_args = _args_text(args)
                    elif tool == self.task and args and not self.cmd_args:
                        self.cmd_args = _args_text(args)
                    # a call nested in a running command (live 2026-12-08: the scene load done by the first go_to_room
                    # of an MCP session) used to replace the task and end it, so the dashboard showed no command
                    # running for the rest of go_to_room; the outer command stays the task until it ends
                    self.task_result = None
                    t = self._now()
                    self.events.append((round(t, 2) if t else None, f"new task received: {tool} ({self.state} at {self.level:.1f} %)"))
                    self.publish()
            except Exception as exc:             # never let dock bookkeeping fail the command (after_call still runs)
                self.error = f"before_call: {type(exc).__name__}: {exc}"[:200]
        try: t0 = self._now()
        except Exception: t0 = None
        return (moves, t0, tool)

    def after_call(self, token, result=None):
        moves, t0 = token[0], token[1]
        tool = token[2] if len(token) > 2 else None
        outermost = False
        if moves:                                    # counted whatever happens below, so the depth never sticks
            with self._flight:
                self._depth = max(0, self._depth - 1)
                outermost = self._depth == 0
        try:
            if not moves and tool and isinstance(result, dict) and result.get("status"):
                self.last_cmd = f"{tool}: {result['status']}"; self.publish()
            if moves and t0 is not None:
                self.account(active=True)           # charge or drain up to now, from the measured docked state
                # the command has ended, whatever it returned: load_scene and the MCP-level wrapper pass no result, and
                # leaving the task set kept the station on "task_received" while the robot stood idle on the dock
                if isinstance(result, dict) and result.get("status") and (outermost or tool == self.task):
                    self.task_result = str(result["status"])
                    self.result_msg = _shorten(_clean(result.get("message", "")), RESULT_MSG_MAX)
                if outermost:
                    if self.task is not None:
                        now = self._now()
                        self.result_tool, self.result_args = self.task, self.cmd_args
                        self.result_dur = None if now is None or self.cmd_t0 is None else max(0.0, now - self.cmd_t0)
                        if self.task_result is None: self.task_result, self.result_msg = "ok", ""
                        self.last_cmd = f"{self.task}: {self.task_result}"
                    self.task = None
                self.account(active=False)
                self.publish()
        except Exception as exc:                 # any bookkeeping error: the command count must still be released below,
            self.error = f"after_call: {type(exc).__name__}: {exc}"[:200]     # or the idle loop (and the lights) stop for good
        finally:
            with self._flight:
                self.in_flight = max(0, self.in_flight - 1)
                if self.in_flight == 0: self.preempt = False
            self.last_activity = time.monotonic()

    # ---- idle loop ------------------------------------------------------------------------------------------------------
    def start(self):
        if self._thread is not None and self._thread.is_alive(): return
        self._stop.clear()
        if hasattr(self.s.nao, "sup"): self.s.nao.step_observer = self.on_step
        self._thread = threading.Thread(target=self._loop, name="orbit-home-dock", daemon=True)
        self._thread.start()

    def stop(self):
        """End the idle loop and tell the station the session closed normally (it shows that, not a link fault)."""
        self._stop.set()
        if getattr(self.s.nao, "step_observer", None) == self.on_step: self.s.nao.step_observer = None
        if self._thread is not None: self._thread.join(timeout=5)
        with self.lock:
            self.publish(phase="closed")

    def _can_idle(self):
        """May the idle loop step the simulation now? Only a running command (which steps Webots itself), a missing
        backend or a lost Webots stop it. The stop latch and a missing scene do NOT: an idle slice moves nothing, and
        freezing the simulation there froze the station lights (and the battery) from every MCP server start
        (RECOVERY_ATTACHED sets the latch) or stop_robot until the next load_scene (fix log #54)."""
        s = self.s
        return (self.in_flight == 0 and not getattr(s, "restart_required", False)
                and getattr(s, "_backend", None) is not None)

    def _loop(self):
        while not self._stop.is_set():
            if not self._can_idle():
                time.sleep(0.05); continue
            with self.lock:
                if not self._can_idle(): continue
                try:
                    self.s.nao.step(SLICE_STEPS)
                    self.error = None                    # the simulation answers again: a past fault is cleared
                    self.account(active=False)
                    self._render()
                    self._slices = getattr(self, "_slices", 0) + 1
                    if self._slices % 80 == 0: self._hud()             # battery figure every ~5 s
                except Exception as exc:                 # Webots gone or restarted: the session reports it on the next call
                    self.error = f"{type(exc).__name__}: {exc}"[:200]
                    time.sleep(1.0); continue
            try:
                if (self.auto_return and self.state == "undocked" and self.in_flight == 0
                        and time.monotonic() - self.last_activity >= self.idle_return_s and self._may_walk_home()):
                    self._walk_home()
            except Exception as exc:                     # the idle thread must survive a failed walk home
                self.error = f"walk home: {type(exc).__name__}: {exc}"[:200]
                self.last_activity = time.monotonic()

    def _may_walk_home(self):
        s = self.s
        try: _, _, _, fallen = s.nao.pose()
        except Exception: return False
        return (not fallen and not getattr(s, "stopped", False) and getattr(s, "scene", None) is not None
                and not s._carry_state and getattr(s, "posture", "standing") == "standing"
                and not s.cleaning.get("paused") and not self.docked())

    def _walk_home(self):
        """Walk to the station in short legs (each holds the idle lock, so no command runs meanwhile); a command that
        arrives in between ends the walk home and runs instead."""
        s = self.s
        st = house.HOME_STATION
        self.preempt = False
        self.auto_returns += 1
        t = self._now(); self.events.append((round(t, 2) if t else None, "idle: walking back to the home station"))
        s._log({"event": "auto_return_start", "battery_pct": round(self.level, 1)})
        s._dbg["task"] = {"tool": "go_to_station", "args": {}, "status": "running", "message": "idle: returning to the home station"}
        result = {"status": "failed", "message": "interrupted"}

        def legs():
            for _ in range(40):
                if self.preempt or s.stopped: return {"status": "preempted", "message": "a new command arrived"}
                with self.lock:
                    if self.preempt: return {"status": "preempted", "message": "a new command arrived"}
                    r = s._walk_path(st["park"], "the home station", deadline=time.monotonic() + 2.5, arrival_tolerance=0.12)
                    self.account(active=True)
                if r["status"] == "ok":
                    with self.lock:
                        return s._t_go_to_station()          # face into the room and settle onto the ring (already close)
                if "time budget" not in str(r.get("message", "")): return r
            return {"status": "failed", "message": "did not reach the home station within 40 legs"}
        self.returning = True; self.task_result = None; self.publish()
        try:
            result = s.command_activity(legs)
        except (RuntimeError, OSError, ConnectionError) as exc:
            result = {"status": "error", "message": str(exc)}
        finally:
            self.returning = False
            try: self.account(active=False)
            except Exception: pass
        s._dbg["task"] = {"tool": "go_to_station", "args": {}, "status": result["status"], "message": "idle: " + str(result.get("message", ""))[:160]}
        s._log({"event": "auto_return_end", "status": result["status"], "message": str(result.get("message", ""))[:200]})
        t = self._now(); self.events.append((round(t, 2) if t else None, f"walk home: {result['status']} ({str(result.get('message', ''))[:80]})"))
        self.last_activity = time.monotonic()
        return result
