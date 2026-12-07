"""HomeDock state, charging and station display without Webots: a stub Supervisor whose pose and clock the test sets."""
import types, unittest

from orbit_ros.nao import house
from orbit_ros.nao import home_dock as hd

PX, PY = house.HOME_STATION["park"]


class _Field:
    def __init__(self): self.value = ""
    def setSFString(self, v): self.value = v


class _Sup:
    def __init__(self): self.t = 0.0; self.field = _Field()
    def getTime(self): return self.t
    def getFromDef(self, name):
        return types.SimpleNamespace(getField=lambda f: self.field) if name == "ORBIT_STATION" else None


class _Nao:
    def __init__(self):
        self.sup = _Sup(); self.xy = (PX, PY); self.yaw = house.HOME_STATION["yaw"]
    def pose(self): return self.xy[0], self.xy[1], self.yaw, False


def dock(level=50.0):
    s = types.SimpleNamespace(nao=_Nao(), _log=lambda e: None, _dbg={}, _show=lambda: None)
    d = hd.HomeDock(s, auto_return=False, start_level=level)
    return d, s.nao


class HomeDockTest(unittest.TestCase):
    def test_charging_continues_while_a_command_starts_on_the_ring(self):
        self.assertGreater(hd.integrate(50.0, 10.0, docked=True, active=True), 50.0)
        self.assertLess(hd.integrate(50.0, 10.0, docked=False, active=True), 50.0)

    def test_time_to_full_follows_the_charge_model(self):
        self.assertIsNone(hd.time_to_full(100.0))
        self.assertAlmostEqual(hd.time_to_full(80.0) - hd.time_to_full(85.0), 5.0 / hd.CHARGE_PER_S, delta=1.0)

    def test_departure_sequence_follows_the_measured_pose(self):
        d, nao = dock(60.0)
        d.account(active=False); nao.sup.t = 10.0; d.account(active=False)
        self.assertEqual(d.state, "charging")
        self.assertTrue(nao.sup.field.value.startswith("charging|"))
        token = d.before_call("go_to_room", moves=True)
        self.assertEqual(d.state, "charging")                    # a command alone does not stop charging
        self.assertTrue(nao.sup.field.value.startswith("task_received|"))
        level = d.level
        nao.sup.t = 12.0; d.on_step()
        self.assertGreater(d.level, level)                       # still on the ring: still charging
        nao.xy = (PX - 0.3, PY); nao.sup.t = 14.0; d.on_step()   # physically left the ring
        self.assertEqual(d.state, "undocked")
        self.assertTrue(nao.sup.field.value.startswith("deployed|"))
        self.assertIn("go_to_room", nao.sup.field.value)
        d.after_call(token, {"status": "ok"})
        self.assertTrue(nao.sup.field.value.startswith("task_done|"))
        self.assertEqual(nao.sup.field.value.split("|")[4], "ok")
        nao.xy = (PX, PY); nao.sup.t = 20.0; d.account(active=False)
        self.assertEqual(d.state, "charging")
        self.assertTrue(nao.sup.field.value.startswith("charging|"))

    def test_station_returns_to_charging_when_a_command_ends_without_a_result(self):
        # live 2026-12-06: load_scene (and the MCP-level wrapper) end with after_call(token) and no result; the task stayed
        # set and the station showed "task_received" while the robot stood idle on the dock
        d, nao = dock(60.0)
        d.account(active=False); nao.sup.t = 5.0
        outer = d.before_call("walk_forward", moves=True)                 # MCP-level wrapper
        inner = d.before_call("walk_forward", moves=True)                 # session-level call with a result
        self.assertTrue(nao.sup.field.value.startswith("task_received|"))
        nao.sup.t = 6.0; d.after_call(inner, {"status": "vetoed"})
        nao.sup.t = 7.0; d.after_call(outer)
        self.assertIsNone(d.task); self.assertEqual(d.task_result, "vetoed")   # the inner status is kept
        self.assertTrue(nao.sup.field.value.startswith("charging|"))
        token = d.before_call("load_scene", moves=True)
        nao.sup.t = 8.0; d.after_call(token)
        self.assertIsNone(d.task)
        self.assertTrue(nao.sup.field.value.startswith("charging|"))

    def test_no_charging_off_the_ring_or_badly_aligned(self):
        d, nao = dock(60.0)
        nao.yaw += 40.0
        d.account(active=False); nao.sup.t = 30.0; d.account(active=False)
        self.assertEqual(d.state, "undocked")
        self.assertLess(d.level, 60.0)
        self.assertTrue(nao.sup.field.value.startswith("standby|"))


def fields(value):
    """customData -> (the five classic fields, {key: value})"""
    parts = value.split("|")
    return parts[:5], dict(p.split("=", 1) for p in parts[5:])


class DashboardFieldsTest(unittest.TestCase):
    """The station dashboard shows only what the session measured or what the call returned."""
    def test_command_progress_and_result_come_from_the_call(self):
        d, nao = dock(60.0)
        d.s.motions = 3
        d.s.mcp_tool_names = ["go_to_room", "look", "stop_robot", "connection_status"]
        d.account(active=False)
        token = d.before_call("go_to_room", moves=True, args={"room": "kitchen"})
        d.s._dbg["target"] = {"label": "kitchen", "x": PX - 2.0, "y": PY}      # set by the navigation of this command
        nao.xy = (PX - 0.5, PY); d.s.motions = 7; nao.sup.t = 4.0; d.on_step()
        classic, kv = fields(nao.sup.field.value)
        self.assertEqual(classic[0], "deployed")
        self.assertEqual(kv["args"], "room=kitchen")
        self.assertEqual(kv["mo"], "4")
        self.assertEqual(kv["nt"], "4"); self.assertEqual(kv["src"], "mcp")
        self.assertEqual(kv["tl"], "go_to_room,look,stop_robot")              # featured and really offered
        self.assertIn("kitchen", kv["pl"])
        nao.xy = (PX - 1.25, PY); nao.sup.t = 6.0; d.on_step()
        _, kv = fields(nao.sup.field.value)
        self.assertAlmostEqual(float(kv["prog"]), 0.5, delta=0.01)             # half the distance closed
        nao.sup.t = 9.0
        d.after_call(token, {"status": "failed", "message": "path blocked | by a chair"})
        classic, kv = fields(nao.sup.field.value)
        self.assertEqual(classic[0], "task_done"); self.assertEqual(classic[4], "failed")
        self.assertEqual(kv["rtool"], "go_to_room"); self.assertEqual(kv["rargs"], "room=kitchen")
        self.assertEqual(kv["rmsg"], "path blocked / by a chair")
        self.assertEqual(kv["rdur"], "9.0")
        self.assertEqual(kv["last"], "go_to_room: failed")
        self.assertNotIn("prog", kv)

    def test_no_progress_value_without_a_measurement(self):
        d, nao = dock(60.0)
        d.account(active=False)
        d.s._dbg["target"] = {"label": "old target", "x": 0.0, "y": 0.0}       # left over from an earlier command
        d.before_call("wave", moves=True)
        nao.xy = (PX - 0.5, PY); nao.sup.t = 2.0; d.on_step()
        _, kv = fields(nao.sup.field.value)
        self.assertNotIn("prog", kv); self.assertNotIn("pl", kv)

    def test_fault_kind_and_closed_session(self):
        d, nao = dock(60.0)
        d.error = "after_call: ValueError: bad value"; d.account(active=False)
        classic, kv = fields(nao.sup.field.value)
        self.assertEqual((classic[0], kv["ek"]), ("error", "service"))
        self.assertIn("ValueError", classic[4])
        d.error = None; d.stop()
        self.assertEqual(nao.sup.field.value.split("|")[0], "closed")


class IdleLoopTest(unittest.TestCase):
    """Fix log #54: the idle loop is what advances Webots time between commands, so the station lights froze whenever it
    refused to step (stop latch, no scene yet after an MCP server attached, or a command count that was never released)."""
    def _dock(self, **state):
        d, nao = dock()
        defaults = dict(stopped=False, scene="living_room", restart_required=False, _backend=nao, _carry_state=None,
                        posture="standing", cleaning={})
        defaults.update(state)
        for k, v in defaults.items(): setattr(d.s, k, v)
        return d

    def test_idle_slices_continue_while_motion_is_latched_or_no_scene_is_loaded(self):
        self.assertTrue(self._dock(stopped=True)._can_idle())
        self.assertTrue(self._dock(scene=None, stopped=True)._can_idle())        # RECOVERY_ATTACHED after a server start

    def test_idle_slices_stop_only_for_a_command_a_lost_webots_or_no_backend(self):
        self.assertFalse(self._dock(restart_required=True)._can_idle())
        self.assertFalse(self._dock(_backend=None)._can_idle())
        d = self._dock(); d.in_flight = 1
        self.assertFalse(d._can_idle())

    def test_no_automatic_walk_home_while_motion_is_latched_or_before_a_scene(self):
        for state in (dict(stopped=True), dict(scene=None)):
            d = self._dock(**state); d.s.nao.xy = (PX - 2.0, PY)
            self.assertFalse(d._may_walk_home(), state)
        d = self._dock(); d.s.nao.xy = (PX - 2.0, PY)
        self.assertTrue(d._may_walk_home())

    def test_command_count_is_released_when_dock_bookkeeping_fails(self):
        d = self._dock()
        def boom(active): raise ValueError("bad value")
        d.account = boom
        token = d.before_call("go_to_room", moves=True)
        d.after_call(token, {"status": "ok"})
        self.assertEqual(d.in_flight, 0)
        self.assertTrue(d._can_idle())
        self.assertIn("ValueError", d.error)


if __name__ == "__main__":
    unittest.main()
