"""Port selection, discovery and the cross-platform Webots launcher, without Webots."""
import json, os, socket, sys, tempfile, unittest
from unittest import mock

from orbit_ros import ports
import orbit_webots


def _listener():
    s = socket.socket(); s.bind(("127.0.0.1", 0)); s.listen(64)
    return s, s.getsockname()[1]


class PortSelectionTest(unittest.TestCase):
    def setUp(self):
        # test sockets get OS-assigned (dynamic-range) ports; the risk check is tested in PortRiskTest
        self.risk = mock.patch.object(ports, "port_risk", return_value=None); self.risk.start()
        self.addCleanup(self.risk.stop)

    def test_free_preferred_port_is_kept(self):
        s, port = _listener(); s.close()
        self.assertEqual(ports.choose_port(port, span=4), port)

    def test_busy_port_falls_back_to_the_next_free_one(self):
        s, port = _listener()
        try:
            self.assertFalse(ports.is_free(port))
            chosen = ports.choose_port(port, span=16)
            self.assertGreater(chosen, port)
            self.assertTrue(ports.is_free(chosen))
        finally:
            s.close()

    def test_default_port_is_configurable(self):
        with mock.patch.dict(os.environ, {"ORBIT_WEBOTS_PORT": "1300"}):
            self.assertEqual(ports.default_port(), 1300)
        with mock.patch.dict(os.environ, {"ORBIT_WEBOTS_PORT": "x"}):
            self.assertEqual(ports.default_port(), 21235)


class PortRiskTest(unittest.TestCase):
    def test_default_port_is_outside_every_os_dynamic_range(self):
        # Windows 49152-65535 (and this development machine's 1024-15000), Linux 32768-60999, macOS 49152-65535
        self.assertEqual(ports.DEFAULT_PORT, 21235)
        for lo, hi in ((49152, 65535), (1024, 15000), (32768, 60999)):
            self.assertFalse(lo <= ports.DEFAULT_PORT <= hi)

    def test_port_inside_the_dynamic_range_is_flagged(self):
        with mock.patch.object(ports, "dynamic_range", return_value=(1024, 15000)), \
             mock.patch.object(ports, "excluded_ranges", return_value=[(50000, 50059)]):
            self.assertIn("dynamic", ports.port_risk(1235))
            self.assertIn("reserved", ports.port_risk(50010))
            self.assertIsNone(ports.port_risk(21235))

    def test_fallback_skips_risky_ports(self):
        s, port = _listener()
        try:
            with mock.patch.object(ports, "port_risk", side_effect=lambda p: "dynamic" if p == port + 1 else None),                  mock.patch.object(ports, "is_free", side_effect=lambda p, h=None: p != port):
                self.assertGreater(ports.choose_port(port, span=16), port + 1)
        finally:
            s.close()


class DiscoveryTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.p = mock.patch.object(ports, "RUNTIME_FILE", os.path.join(self.tmp.name, "rt.json")); self.p.start()
        self.env = mock.patch.dict(os.environ, {}, clear=False); self.env.start()
        os.environ.pop("WEBOTS_CONTROLLER_URL", None); os.environ.pop("ORBIT_WEBOTS_PORT", None)

    def tearDown(self):
        self.env.stop(); self.p.stop(); self.tmp.cleanup()

    def test_recorded_port_is_found_while_it_listens(self):
        s, port = _listener()
        try:
            ports.write_runtime(port, pid=1)
            self.assertEqual(ports.endpoint()[1], port)
            self.assertEqual(ports.ensure_env(), f"tcp://127.0.0.1:{port}/orbit_nao")
            self.assertEqual(os.environ["WEBOTS_CONTROLLER_URL"], ports.url_for(port))
        finally:
            s.close()

    def test_stale_record_falls_back_to_the_default(self):
        s, port = _listener(); s.close()
        ports.write_runtime(port)
        self.assertEqual(ports.endpoint()[1], ports.DEFAULT_PORT)

    def test_explicit_url_wins(self):
        s, port = _listener()
        try:
            ports.write_runtime(port)
            os.environ["WEBOTS_CONTROLLER_URL"] = "tcp://127.0.0.1:1299/orbit_nao"
            self.assertEqual(ports.endpoint()[:2], ("127.0.0.1", 1299))
        finally:
            s.close()

    def test_non_tcp_url_has_no_port(self):
        os.environ["WEBOTS_CONTROLLER_URL"] = "ipc://1234/orbit_nao"
        self.assertEqual(ports.endpoint()[:2], (None, None))

    def test_runtime_record_round_trip_and_clear(self):
        data = ports.write_runtime(1300, pid=42, world="w.wbt")
        self.assertEqual(ports.read_runtime()["port"], 1300)
        self.assertEqual(data["url"], "tcp://127.0.0.1:1300/orbit_nao")
        ports.clear_runtime(1301)
        self.assertIsNotNone(ports.read_runtime())
        ports.clear_runtime(1300)
        self.assertIsNone(ports.read_runtime())

    def test_corrupt_record_is_ignored(self):
        with open(ports.RUNTIME_FILE, "w") as fh: fh.write("{not json")
        self.assertIsNone(ports.read_runtime())
        self.assertEqual(ports.endpoint()[1], ports.DEFAULT_PORT)

    def test_mcp_server_uses_the_discovered_port(self):
        import orbit_mcp_server
        s, port = _listener()
        try:
            ports.write_runtime(port)
            self.assertEqual(orbit_mcp_server._controller_endpoint()[1], port)
            self.assertEqual(orbit_mcp_server._WebotsControllerLock().port, port)
            from orbit_ros.nao import humanoid
            self.assertEqual(humanoid.controller_endpoint()[1], port)
        finally:
            s.close()


class LauncherTest(unittest.TestCase):
    def setUp(self):
        # test sockets get OS-assigned (dynamic-range) ports; the risk check is tested in PortRiskTest
        self.risk = mock.patch.object(ports, "port_risk", return_value=None); self.risk.start()
        self.addCleanup(self.risk.stop)
        # no test may write a Webots console file into the real logs/webots/
        self.console = mock.patch.object(orbit_webots, "_console_log", return_value=None); self.console.start()
        self.addCleanup(self.console.stop)

    def test_webots_executable_per_platform(self):
        with tempfile.TemporaryDirectory() as home:
            cases = {"win32": os.path.join(home, "msys64", "ucrt64", "bin", "webots.exe"),
                     "darwin": os.path.join(home, "MacOS", "webots"),
                     "linux": os.path.join(home, "webots")}
            for platform, path in cases.items():
                os.makedirs(os.path.dirname(path), exist_ok=True)
                open(path, "w").close()
                self.assertEqual(orbit_webots.webots_executable(home, platform), path, platform)
                os.remove(path)
            self.assertIsNone(orbit_webots.webots_executable(home, "linux"))

    def test_stop_never_touches_a_process_that_is_not_this_project_world(self):
        with tempfile.TemporaryDirectory() as d, mock.patch.object(ports, "RUNTIME_FILE", os.path.join(d, "rt.json")):
            ports.write_runtime(1300, pid=os.getpid())
            proc = mock.Mock()
            with mock.patch.object(orbit_webots, "_process", return_value=(proc, "python unrelated.py")):
                self.assertEqual(orbit_webots.stop()["status"], "stale_record_removed")
            proc.terminate.assert_not_called(); proc.kill.assert_not_called()
            self.assertIsNone(ports.read_runtime())

    def test_start_reuses_the_running_project_webots(self):
        s, port = _listener()
        try:
            with tempfile.TemporaryDirectory() as d, mock.patch.object(ports, "RUNTIME_FILE", os.path.join(d, "rt.json")):
                ports.write_runtime(port, pid=4242)
                with mock.patch.object(orbit_webots, "ours", return_value=object()), \
                     mock.patch.object(orbit_webots.subprocess, "Popen") as popen:
                    r = orbit_webots.start()
                self.assertEqual((r["status"], r["port"]), ("running", port))
                popen.assert_not_called()
        finally:
            s.close()

    def test_start_on_another_port_does_not_return_or_replace_the_running_one(self):
        s, port = _listener()
        try:
            with tempfile.TemporaryDirectory() as d, mock.patch.object(ports, "RUNTIME_FILE", os.path.join(d, "rt.json")):
                ports.write_runtime(port, pid=4242)
                with mock.patch.object(orbit_webots, "ours", return_value=object()), \
                     mock.patch.object(orbit_webots.subprocess, "Popen") as popen:
                    with self.assertRaises(SystemExit) as cm:
                        orbit_webots.start(port=port + 1)
                    self.assertIn(f"already running on port {port}", str(cm.exception))
                    self.assertEqual(orbit_webots.start(port=port)["status"], "running")
                popen.assert_not_called()
                self.assertEqual(ports.read_runtime()["port"], port)
        finally:
            s.close()

    def test_start_takes_the_next_free_port_when_the_default_is_busy(self):
        s, busy = _listener()
        try:
            with tempfile.TemporaryDirectory() as d, mock.patch.object(ports, "RUNTIME_FILE", os.path.join(d, "rt.json")), \
                 mock.patch.dict(os.environ, {"ORBIT_WEBOTS_PORT": str(busy)}), \
                 mock.patch.object(orbit_webots, "find_webots", return_value="webots"), \
                 mock.patch.object(orbit_webots, "_listener_pid", return_value=99):
                launched = {}
                def fake_popen(args, **kw):
                    port = int(next(a for a in args if a.startswith("--port=")).split("=")[1])
                    srv = socket.socket(); srv.bind(("127.0.0.1", port)); srv.listen(64); launched["srv"] = srv
                    return mock.Mock(poll=lambda: None, pid=7)
                with mock.patch.object(orbit_webots.subprocess, "Popen", side_effect=fake_popen), \
                     mock.patch.object(ports, "listening_ports", side_effect=lambda pids: [launched["srv"].getsockname()[1]]):
                    r = orbit_webots.start(timeout=5)
                launched["srv"].close()
                self.assertGreater(r["port"], busy)
                self.assertEqual(ports.read_runtime()["port"], r["port"])
        finally:
            s.close()


    def test_start_restarts_when_webots_moved_off_the_requested_port(self):
        # Root cause of the old port problem: the requested port is taken (e.g. as the local port of an outgoing
        # connection) after the free check, Webots silently listens on the next one. The launcher must not wait on the
        # wrong port or record it: it stops that Webots and starts again on a port it checked.
        with tempfile.TemporaryDirectory() as d, mock.patch.object(ports, "RUNTIME_FILE", os.path.join(d, "rt.json")), \
             mock.patch.object(orbit_webots, "find_webots", return_value="webots"), \
             mock.patch.object(orbit_webots, "_listener_pid", return_value=99), \
             mock.patch.object(orbit_webots, "_kill_tree") as kill, \
             mock.patch.object(orbit_webots, "_console_log", return_value=None), \
             mock.patch.object(ports, "choose_port", side_effect=lambda p=None, *a, **k: p):
            asked = []
            def fake_popen(args, **kw):
                asked.append(int(next(a for a in args if a.startswith("--port=")).split("=")[1]))
                return mock.Mock(poll=lambda: None, pid=len(asked))
            moved = {1: 21236}                                       # first Webots moved from 21235 to 21236
            with mock.patch.object(orbit_webots.subprocess, "Popen", side_effect=fake_popen), \
                 mock.patch.object(orbit_webots, "_tree", return_value=[]), \
                 mock.patch.object(ports, "listening_ports", side_effect=lambda pids: [moved.get(pids[0], asked[-1])]):
                r = orbit_webots.start(port=21235, timeout=5)
            self.assertEqual(asked, [21235, 21237])
            kill.assert_called_once_with(1)
            self.assertEqual(r["port"], 21237)
            self.assertIn("taken at start", r["selected_by"])
            self.assertEqual(ports.read_runtime()["port"], 21237)

    def test_start_keeps_the_webots_console_in_a_log_file(self):
        # The Webots console (motor-limit warnings, extern controller connect/disconnect) used to go to DEVNULL, so a
        # warning or a dropped connection could not be checked after a run. It now goes to a file.
        with tempfile.TemporaryDirectory() as d, mock.patch.object(ports, "RUNTIME_FILE", os.path.join(d, "rt.json")), \
             mock.patch.object(orbit_webots, "find_webots", return_value="webots"), \
             mock.patch.object(orbit_webots, "_listener_pid", return_value=99), \
             mock.patch.object(ports, "choose_port", side_effect=lambda p=None, *a, **k: p):
            log = open(os.path.join(d, "console.log"), "ab")
            seen = {}
            def fake_popen(args, **kw):
                seen.update(args=args, stdout=kw.get("stdout"), stderr=kw.get("stderr"))
                return mock.Mock(poll=lambda: None, pid=1)
            with mock.patch.object(orbit_webots, "_console_log", return_value=log), \
                 mock.patch.object(orbit_webots.subprocess, "Popen", side_effect=fake_popen), \
                 mock.patch.object(orbit_webots, "_tree", return_value=[]), \
                 mock.patch.object(ports, "listening_ports", return_value=[21235]):
                r = orbit_webots.start(port=21235, timeout=5)
            self.assertIn("--stdout", seen["args"]); self.assertIn("--stderr", seen["args"])
            self.assertIs(seen["stdout"], log); self.assertIs(seen["stderr"], log)
            self.assertEqual(r["console_log"], log.name)
            self.assertTrue(log.closed)


if __name__ == "__main__":
    unittest.main()
