"""The NAO MCP server: JSON-RPC protocol, the real entry point as a subprocess, the official SDK client and the client configs."""
import asyncio, io, json, os, subprocess, sys, unittest
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT)
from unittest import mock
from orbit_ros.nao.humanoid import HumanoidSession, FakeNao
from orbit_ros.nao.mcp_server import HumanoidMcpServer, PROTOCOL_VERSIONS

SERVER = os.path.join(ROOT, "orbit_mcp_server.py")


def session(sim="fake"):
    if sim == "fake":
        s = HumanoidSession(sim="fake", log_dir=False, memory=False, backend=FakeNao())
    else:
        s = HumanoidSession(sim=sim, log_dir=False, memory=False)
    return s


class TestProtocol(unittest.TestCase):
    def rpc(self, srv, method, params=None, mid=1):
        return srv.handle({"jsonrpc": "2.0", "id": mid, "method": method, "params": params or {}})

    def test_initialize_negotiation(self):
        srv = HumanoidMcpServer(session(), "t")
        for v in PROTOCOL_VERSIONS: self.assertEqual(self.rpc(srv, "initialize", {"protocolVersion": v})["result"]["protocolVersion"], v)
        r = self.rpc(srv, "initialize", {"protocolVersion": "1999-01-01"})["result"]
        self.assertEqual(r["protocolVersion"], PROTOCOL_VERSIONS[0]); self.assertIn("tools", r["capabilities"]); self.assertTrue(r["instructions"])
        self.assertIn("NAO", r["serverInfo"]["title"])

    def test_tools_list_schemas(self):
        srv = HumanoidMcpServer(session(), "t")
        tools = {t["name"]: t for t in self.rpc(srv, "tools/list")["result"]["tools"]}
        steps = tools["walk_forward"]["inputSchema"]["properties"]["steps"]
        self.assertEqual((steps["type"], steps["minimum"], steps["maximum"]), ("integer", 1, 6))
        self.assertTrue(tools["get_pose"]["annotations"]["readOnlyHint"])
        self.assertIn("at", tools["camera"]["inputSchema"]["properties"])
        for t in tools.values(): self.assertEqual(t["inputSchema"]["type"], "object")
        for name in ("load_scene", "go_to_room", "dock_status", "stop_robot"): self.assertIn(name, tools)

    def test_tools_call_results_and_errors(self):
        srv = HumanoidMcpServer(session(), "t")
        self.rpc(srv, "tools/call", {"name": "load_scene", "arguments": {"scene": "living_room"}})
        r = self.rpc(srv, "tools/call", {"name": "walk_forward", "arguments": {"steps": 1}})["result"]
        self.assertFalse(r["isError"]); self.assertEqual(json.loads(r["content"][0]["text"])["status"], "ok")
        r = self.rpc(srv, "tools/call", {"name": "walk_forward", "arguments": {"steps": 9}})["result"]
        self.assertTrue(r["isError"]); self.assertEqual(json.loads(r["content"][0]["text"])["status"], "rejected")
        r = self.rpc(srv, "tools/call", {"name": "load_scene", "arguments": {"scene": "mars"}})["result"]
        self.assertTrue(r["isError"])
        self.assertEqual(self.rpc(srv, "tools/call", {"name": "fly", "arguments": {}})["error"]["code"], -32602)
        self.assertEqual(self.rpc(srv, "tools/call", {"name": "get_pose", "arguments": [1]})["error"]["code"], -32602)
        self.assertEqual(self.rpc(srv, "resources/list")["error"]["code"], -32601)
        self.assertEqual(self.rpc(srv, "ping")["result"], {})
        for invalid_params in ([], None, "invalid"):
            r = srv.handle({"jsonrpc": "2.0", "id": 4, "method": "ping", "params": invalid_params})
            self.assertEqual(r["error"]["code"], -32602)
        self.assertIsNone(srv.handle({"jsonrpc": "2.0", "method": "notifications/initialized", "params": []}))
        self.assertIsNone(srv.handle({"jsonrpc": "2.0", "method": "notifications/initialized"}))
        self.assertEqual(srv.handle({"id": 3})["error"]["code"], -32600)

    def test_serve_stream(self):
        srv = HumanoidMcpServer(session(), "t")
        inp = io.BytesIO(b'{"jsonrpc":"2.0","id":1,"method":"ping"}\n\nnot json\n'
                         b'[{"jsonrpc":"2.0","id":2,"method":"ping"},{"jsonrpc":"2.0","method":"notifications/x"}]\n')
        out = io.BytesIO(); srv.serve(inp, out)
        lines = [json.loads(l) for l in out.getvalue().decode().splitlines()]
        self.assertEqual(lines[0]["result"], {}); self.assertEqual(lines[1]["error"]["code"], -32700); self.assertEqual(lines[2][0]["id"], 2)

    def test_webots_missing_is_a_tool_error(self):
        """--sim webots without Webots: the AI client gets a clear tool error and the server keeps running (no crash, no fallback)."""
        with mock.patch("orbit_ros.nao.sim_select.ensure_webots_controller",
                        side_effect=RuntimeError("Webots not found (test isolation)")):
            srv = HumanoidMcpServer(session(sim="webots"), "t")
            r = self.rpc(srv, "tools/call", {"name": "get_pose", "arguments": {}})["result"]
        self.assertTrue(r["isError"]); self.assertIn("Webots not found", r["content"][0]["text"])
        self.assertEqual(self.rpc(srv, "ping", mid=2)["result"], {})


class TestServerProcess(unittest.TestCase):
    """The real entry point as a subprocess, exactly as an AI client starts it."""
    def test_selftest_fake(self):
        import tempfile
        with tempfile.TemporaryDirectory() as d:
            p = subprocess.run([sys.executable, SERVER, "--selftest", "--sim", "fake", "--no-memory", "--log-dir", d],
                               capture_output=True, text=True, timeout=180, cwd=ROOT)
            self.assertEqual(p.returncode, 0, p.stdout + p.stderr); self.assertIn("SELF-TEST PASSED", p.stdout)

    def test_stdout_is_protocol_only(self):
        """Prints from the server side (startup banner, simulator messages) must go to stderr, never into the protocol stream."""
        import tempfile
        with tempfile.TemporaryDirectory() as d:
            msgs = [{"jsonrpc": "2.0", "id": 1, "method": "initialize", "params": {"protocolVersion": "2025-06-18", "capabilities": {}}},
                    {"jsonrpc": "2.0", "method": "notifications/initialized"},
                    {"jsonrpc": "2.0", "id": 2, "method": "tools/call", "params": {"name": "load_scene", "arguments": {"scene": "living_room"}}},
                    {"jsonrpc": "2.0", "id": 3, "method": "tools/call", "params": {"name": "get_pose", "arguments": {}}}]
            code = "import builtins,runpy,sys; sys.argv=[%r,'--sim','fake','--no-memory','--log-dir',%r]; " \
                   "print('noise on stdout before serving'); runpy.run_path(%r, run_name='__main__')" % (SERVER, d, SERVER)
            # the noise above is printed BEFORE serve() claims stdout, so it must be the only non-JSON line
            p = subprocess.run([sys.executable, "-c", code], input="\n".join(map(json.dumps, msgs)) + "\n", capture_output=True, text=True, timeout=120, cwd=ROOT)
            lines = p.stdout.splitlines()
            self.assertEqual(lines[0], "noise on stdout before serving")
            replies = [json.loads(l) for l in lines[1:]]
            self.assertEqual([r["id"] for r in replies], [1, 2, 3])
            self.assertIn("[orbit-mcp]", p.stderr)

    def test_official_sdk_client(self):
        """Interoperability with the official MCP Python SDK client (skipped when the `mcp` package is not installed)."""
        try:
            from mcp import ClientSession
            from mcp.client.stdio import stdio_client, StdioServerParameters
        except ImportError:
            self.skipTest("mcp package not installed (pip install mcp) - optional interoperability check")
        import tempfile
        async def run(d):
            p = StdioServerParameters(command=sys.executable, args=[SERVER, "--sim", "fake", "--no-memory", "--log-dir", d], cwd=ROOT)
            async with stdio_client(p) as streams:
                async with ClientSession(streams[0], streams[1]) as s:
                    await s.initialize()
                    names = [t.name for t in (await s.list_tools()).tools]
                    await s.call_tool("load_scene", {"scene": "living_room"})
                    ok = await s.call_tool("walk_forward", {"steps": 1})
                    bad = await s.call_tool("walk_forward", {"steps": 9})
                    return names, ok, bad
        with tempfile.TemporaryDirectory() as d:
            names, ok, bad = asyncio.run(run(d))
        self.assertIn("go_to_room", names)
        self.assertFalse(getattr(ok, "is_error", getattr(ok, "isError", None)))
        self.assertTrue(getattr(bad, "is_error", getattr(bad, "isError", None)))
        self.assertEqual(json.loads(bad.content[0].text)["status"], "rejected")


class TestClientConfigs(unittest.TestCase):
    def test_attach_existing_requires_nao_webots(self):
        import orbit_mcp_server
        args = orbit_mcp_server.build_parser().parse_args(
            ["--robot", "nao", "--sim", "webots", "--attach-existing"])
        self.assertTrue(orbit_mcp_server.resolve(args).attach_existing)
        invalid = orbit_mcp_server.build_parser().parse_args(
            ["--sim", "fake", "--attach-existing"])
        with self.assertRaisesRegex(SystemExit, "--attach-existing requires"):
            orbit_mcp_server.resolve(invalid)

    def test_health_check_does_not_import_humanoid(self):
        code = ("import sys; sys.argv=['orbit_mcp_server.py','--health-check','--robot','nao','--sim','webots']; "
                "import orbit_mcp_server; orbit_mcp_server.main(); print('humanoid_loaded=' + str('orbit_ros.nao.humanoid' in sys.modules))")
        p = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, timeout=30, cwd=ROOT)
        self.assertIn("humanoid_loaded=False", p.stdout)

    def test_verify_robot_health_check_refuses_active_controller_lock(self):
        import orbit_mcp_server
        args = type("Args", (), {"robot": "nao", "sim": "webots", "verify_robot": True,
                                 "scene": "living_room"})()
        # endpoint fixed: with a project Webots running, ports.endpoint() probes the recorded port itself
        endpoint = ("127.0.0.1", 21235, "tcp://127.0.0.1:21235/orbit_nao")
        with mock.patch.object(orbit_mcp_server, "_controller_endpoint", return_value=endpoint), \
             mock.patch.object(orbit_mcp_server._WebotsControllerLock, "acquire",
                               side_effect=RuntimeError("controller already owned")), \
             mock.patch("socket.create_connection") as connect, \
             mock.patch("orbit_ros.nao.humanoid.HumanoidSession") as session:
            self.assertEqual(orbit_mcp_server.health_check(args), 2)
        connect.assert_not_called()
        session.assert_not_called()

    def test_verify_robot_health_check_closes_probe_before_controller_attach(self):
        import orbit_mcp_server
        args = type("Args", (), {"robot": "nao", "sim": "webots", "verify_robot": True,
                                 "scene": "living_room"})()
        lock = mock.Mock()
        lock.acquire.return_value = lock
        probe = mock.MagicMock()
        controller_session = mock.Mock()
        controller_session.nao.pose.return_value = (1.0, 2.0, 90.0, False)

        def build_session(**kwargs):
            probe.__exit__.assert_called_once()
            return controller_session

        with mock.patch.object(orbit_mcp_server, "_WebotsControllerLock", return_value=lock), \
             mock.patch("socket.create_connection", return_value=probe), \
             mock.patch("orbit_ros.nao.humanoid.HumanoidSession", side_effect=build_session):
            self.assertEqual(orbit_mcp_server.health_check(args), 0)
        lock.release.assert_called_once()

    def test_webots_controller_lock_rejects_duplicate_owner(self):
        import tempfile
        import orbit_mcp_server
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "orbit.lock")
            # the lock file is per port under ROOT: isolate both, so a live session's real lock is never touched
            with mock.patch.object(orbit_mcp_server, "ROOT", d):
                first = orbit_mcp_server._WebotsControllerLock().acquire()
                try:
                    with self.assertRaisesRegex(RuntimeError, "already running"):
                        orbit_mcp_server._WebotsControllerLock().acquire()
                finally:
                    first.release()

    def test_controller_lock_is_per_webots_port(self):
        # A session on another Webots instance (its own port) must not be refused because the default session on 21235
        # holds its lock; the same port stays exclusive.
        import tempfile
        import orbit_mcp_server
        with tempfile.TemporaryDirectory() as d:
            with mock.patch.object(orbit_mcp_server, "ROOT", d):
                default = orbit_mcp_server._WebotsControllerLock(port=21235).acquire()
                other = orbit_mcp_server._WebotsControllerLock(port=1236).acquire()
                try:
                    with self.assertRaisesRegex(RuntimeError, "port 1236"):
                        orbit_mcp_server._WebotsControllerLock(port=1236).acquire()
                    with self.assertRaisesRegex(RuntimeError, "port 21235"):
                        orbit_mcp_server._WebotsControllerLock(port=21235).acquire()
                finally:
                    other.release(); default.release()

    def test_controller_endpoint_follows_webots_controller_url(self):
        import orbit_mcp_server
        with mock.patch.dict(os.environ, {"WEBOTS_CONTROLLER_URL": "tcp://127.0.0.1:1238/orbit_nao"}):
            self.assertEqual(orbit_mcp_server._controller_endpoint()[:2], ("127.0.0.1", 1238))
            self.assertEqual(orbit_mcp_server._WebotsControllerLock().port, 1238)
        from orbit_ros import ports
        with mock.patch.dict(os.environ, {}, clear=False), mock.patch.object(ports, "read_runtime", return_value=None):
            os.environ.pop("WEBOTS_CONTROLLER_URL", None); os.environ.pop("ORBIT_WEBOTS_PORT", None)
            self.assertEqual(orbit_mcp_server._controller_endpoint()[1], 21235)

    def test_make_session_connects_to_webots_directly(self):
        # NAO + Webots builds a direct in-process HumanoidSession (the extern controller); no relay process.
        import orbit_mcp_server
        args = type("Args", (), {"robot": "nao", "sim": "webots",
                                 "max_calls": 10, "log_dir": False, "scene": "living_room", "no_memory": True, "memory_db": None,
                                 "attach_existing": True})()
        with mock.patch("orbit_ros.nao.humanoid.HumanoidSession", return_value="direct-session") as hs, \
             mock.patch("orbit_ros.nao.nao_memory.NaoMemory"):
            self.assertEqual(orbit_mcp_server.make_session(args), "direct-session")
        hs.assert_called_once()
        self.assertEqual(hs.call_args.kwargs.get("sim"), "webots")
        self.assertTrue(hs.call_args.kwargs.get("attach_existing"))

    def test_print_config(self):
        p = subprocess.run([sys.executable, SERVER, "--print-config"], capture_output=True, text=True, timeout=60, cwd=ROOT)
        cfg = json.loads(p.stdout)["mcpServers"]["orbit-nao-webots"]
        self.assertEqual(cfg["command"], sys.executable)
        # NAO + Webots: --keep-alive is part of the correct client config so stopping the AI client does not drop the
        # single extern controller (Webots would otherwise fall back to "Waiting for connection").
        self.assertEqual(cfg["args"], [SERVER, "--robot", "nao", "--sim", "webots", "--keep-alive"])
        self.assertNotIn("--bridge-only", cfg["args"]); self.assertNotIn("--direct", cfg["args"])

    def test_print_config_rejects_fake_nao_mcp(self):
        p = subprocess.run([sys.executable, SERVER, "--robot", "nao", "--sim", "fake", "--print-config"],
                           capture_output=True, text=True, timeout=30, cwd=ROOT)
        self.assertNotEqual(p.returncode, 0)
        self.assertIn("NAO MCP client configurations require live Webots", p.stderr)

    def test_config_files(self):
        vs = json.load(open(os.path.join(ROOT, ".vscode", "mcp.json"), encoding="utf-8"))
        self.assertEqual(set(vs["servers"]), {"orbit-nao-webots"})
        srv = vs["servers"]["orbit-nao-webots"]; self.assertEqual(srv["type"], "stdio")
        self.assertEqual(srv["cwd"], "${workspaceFolder}")
        self.assertEqual(srv["command"], "powershell.exe")
        self.assertIn("${workspaceFolder}/START_STOP_ORBIT.ps1", srv["args"])
        self.assertIn("-Mode", srv["args"]); self.assertIn("mcp", srv["args"])
        self.assertNotIn("--bridge-only", srv["args"]); self.assertNotIn("--direct", srv["args"])
        cd = json.load(open(os.path.join(ROOT, "configs", "claude_desktop_config.example.json"), encoding="utf-8"))
        self.assertTrue(cd["mcpServers"]["orbit-nao-webots"]["args"][0].endswith("orbit_mcp_server.py"))
        self.assertIn("--keep-alive", cd["mcpServers"]["orbit-nao-webots"]["args"])
        self.assertNotIn("--bridge-only", cd["mcpServers"]["orbit-nao-webots"]["args"])
        launch = json.load(open(os.path.join(ROOT, ".vscode", "launch.json"), encoding="utf-8"))["configurations"]
        mcp = [c for c in launch if "orbit_mcp_server.py" in c.get("program", "")]
        self.assertEqual(len(mcp), 1)
        self.assertEqual(mcp[0]["cwd"], "${workspaceFolder}")
        self.assertEqual(mcp[0]["python"], "${workspaceFolder}/.venv/Scripts/python.exe")
        self.assertEqual(mcp[0]["preLaunchTask"], "Start Webots (NAO house)")
        self.assertIn("--selftest", mcp[0]["args"])
        self.assertIn("--sim", mcp[0]["args"]); self.assertIn("webots", mcp[0]["args"])
        self.assertNotIn("--bridge-only", mcp[0]["args"])
        tasks = json.load(open(os.path.join(ROOT, ".vscode", "tasks.json"), encoding="utf-8"))["tasks"]
        self.assertIn("Start Webots (NAO house)", {t["label"] for t in tasks})

    def test_controller_port_is_defined_only_in_orbit_ros_ports(self):
        # The port is resolved at run time (orbit_ros.ports: WEBOTS_CONTROLLER_URL, the runtime record, the default
        # 21235). No client config, launcher, VS Code entry, tool or module may carry a port of its own, and none of the
        # retired ports (1235/1236 in the dynamic port range, the 1240 relay) may come back.
        import re
        files = [os.path.join(".vscode", n) for n in ("mcp.json", "launch.json", "tasks.json")] + \
                [os.path.join("configs", n) for n in ("claude_desktop_config.example.json", "gemini_settings.example.json")] + \
                ["START_STOP_ORBIT.ps1", "orbit_webots.py", "orbit_mcp_server.py", "orbit_chat.py", ".env.example"]
        for base in ("orbit_ros", "tools"):
            for dirpath, _, names in os.walk(os.path.join(ROOT, base)):
                files += [os.path.relpath(os.path.join(dirpath, n), ROOT) for n in names if n.endswith((".py", ".ps1"))]
        bad = re.compile(r"(?<![\d.])(1235|1236|1240)(?![\d.])|--port=\d|127\.0\.0\.1:\d")
        allowed = {os.path.join("orbit_ros", "ports.py"),            # the one definition; explains the old default
                   ".env.example",                                   # documents the default for users
                   os.path.join("tools", "live", "port_isolation_live.py")}   # reproduces the old 1235/1236 problem
        for rel in files:
            if rel in allowed or not os.path.exists(os.path.join(ROOT, rel)):
                continue
            with open(os.path.join(ROOT, rel), encoding="utf-8") as f:
                hits = [l.strip() for l in f if bad.search(l)]
            self.assertEqual(hits, [], f"{rel} carries its own controller port")


if __name__ == "__main__": unittest.main()
