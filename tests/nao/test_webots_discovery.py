"""v0.14.2: `--sim webots` finds Webots by itself (sim_select.ensure_webots_controller). No Webots is installed here: a stand-in Webots
folder with a stub `controller` module checks that the module is found and loaded; nothing here shows that the real Webots works."""
import json, os, re, sys, tempfile, unittest
from unittest import mock
from orbit_ros.nao import sim_select, webots_env

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

class WebotsDiscoveryTests(unittest.TestCase):
    def setUp(self):
        self.path0, self.mods0 = list(sys.path), dict(sys.modules)
        sys.modules.pop("controller", None)
    def tearDown(self):
        sys.path[:] = self.path0
        for k in set(sys.modules) - set(self.mods0): sys.modules.pop(k, None)

    def fake_webots(self):
        temp_home = tempfile.TemporaryDirectory()
        self.addCleanup(temp_home.cleanup)
        home = os.path.realpath(temp_home.name); py = os.path.join(home, "lib", "controller", "python"); os.makedirs(py)
        with open(os.path.join(py, "controller.py"), "w") as f: f.write("class Supervisor:\n    STUB = True\n")
        return home

    def test_finds_webots_from_webots_home(self):
        home = self.fake_webots()
        with mock.patch.dict(os.environ, {"WEBOTS_HOME": home}), mock.patch("orbit_ros.env_config.load_env", lambda *a, **k: []):
            self.assertEqual(sim_select.ensure_webots_controller(), home)
            import controller
            self.assertTrue(controller.Supervisor.STUB)

    def test_ucrt_runtime_precedes_legacy_mingw_on_path(self):
        home = self.fake_webots()
        with mock.patch.dict(os.environ, {"PATH": "existing"}):
            webots_env.setup_webots(home)
            path = os.environ["PATH"].split(os.pathsep)
        ucrt = os.path.join(home, "msys64", "ucrt64", "bin")
        mingw = os.path.join(home, "msys64", "mingw64", "bin")
        self.assertLess(path.index(ucrt), path.index(mingw))

    def test_house_texture_maps_are_bundled_with_the_custom_proto(self):
        world_path = os.path.join(ROOT, "webots", "worlds", "orbit_house.wbt")
        with open(world_path, encoding="utf-8") as fh:
            world = fh.read()
        textures = set(re.findall(r'"\.\./protos/textures/([^"]+)"', world))
        texture_root = os.path.join(ROOT, "webots", "protos", "textures")
        missing = [path for path in textures if not os.path.isfile(os.path.join(texture_root, path))]
        self.assertTrue(textures)
        self.assertEqual(missing, [])
        self.assertTrue(os.path.isfile(os.path.join(texture_root, "LICENSE")))
        self.assertNotIn("webots://projects/appearances/protos/textures/", world)

    def test_house_uses_pinned_r2027a_asset_urls(self):
        world_path = os.path.join(ROOT, "webots", "worlds", "orbit_house.wbt")
        with open(world_path, encoding="utf-8") as fh:
            world = fh.read()
        self.assertIn("#VRML_SIM R2027a utf8", world)
        self.assertIn("https://raw.githubusercontent.com/cyberbotics/webots/R2027a/projects/", world)
        self.assertNotIn("webots://projects/", world)

    def test_custom_material_maps_use_high_quality_filtering(self):
        material_path = os.path.join(ROOT, "webots", "protos", "OrbitPBRMaterial.proto")
        with open(material_path, encoding="utf-8") as fh:
            material = fh.read()
        self.assertEqual(material.count("ImageTexture { url IS"), 4)
        self.assertEqual(material.count("filtering 5"), 4)

    def test_nothing_to_do_inside_webots(self):
        sys.modules["controller"] = type(sys)("controller")
        self.assertIsNone(sim_select.ensure_webots_controller())

    def test_clear_error_without_webots(self):
        with mock.patch("orbit_ros.nao.webots_env.find_webots_home", lambda env=None: None), \
             mock.patch("orbit_ros.env_config.load_env", lambda *a, **k: []):
            with self.assertRaises(RuntimeError) as cm: sim_select.ensure_webots_controller()
        self.assertIn("WEBOTS_HOME", str(cm.exception))

    def test_finds_webots_installed_anywhere(self):
        """v0.16.2: without WEBOTS_HOME, Webots is found from the list of installed programs, the PATH, or a folder on another drive."""
        none = dict(defaults=lambda env: [], registry=lambda: [], which=lambda name: None, drives=lambda env: [])   # the real Webots of this PC is not looked at
        self.assertIsNone(webots_env.find_webots_home({}, **none))
        home = self.fake_webots()
        self.assertEqual(webots_env.find_webots_home({}, **dict(none, registry=lambda: [home])), home)
        self.assertEqual(webots_env.find_webots_home({}, **dict(none, drives=lambda env: ["/nowhere", home])), home)
        exe = os.path.join(home, "msys64", "mingw64", "bin", "webots.exe"); os.makedirs(os.path.dirname(exe)); open(exe, "w").close()
        self.assertEqual(webots_env.find_webots_home({}, **dict(none, which=lambda name: exe)), home)
        self.assertEqual(webots_env.find_webots_home({"WEBOTS_HOME": home}, **none), home)

    def test_webots_finder_is_merged_into_start_launcher(self):
        with open(os.path.join(ROOT, "START_STOP_ORBIT.ps1"), encoding="utf-8") as fh:
            src = fh.read()
        self.assertIn("function Find-WebotsExe", src)
        self.assertNotIn(r"tools\find_webots.ps1", src)
        for needle in ("Uninstall", "Get-Command", "Get-PSDrive", "WEBOTS_HOME"): self.assertIn(needle, src)
        self.assertIn("$Matches[1].Trim().Trim('\"')", src)
        self.assertIn(r"\msys64\ucrt64\bin\webots.exe", src)
        self.assertIn(r"\msys64\mingw64\bin\webots.exe", src)

    def test_voice_launcher_forwards_language_and_checks_controller_owner(self):
        with open(os.path.join(ROOT, "START_STOP_ORBIT.ps1"), encoding="utf-8") as fh:
            src = fh.read()
        self.assertIn('[string]$Language = ""', src)
        self.assertIn('if ($Language) { $voiceArgs += @("--language", $Language) }', src)
        self.assertIn("Assert-NoExistingMcpController", src)
        self.assertIn('if ($Mode -eq "voice" -and $Fake)', src)
        self.assertIn("function Stop-Orbit", src)
        self.assertNotIn(r"tools\stop_orbit.ps1", src)

    def test_one_click_start_prepares_environment_then_starts_webots(self):
        with open(os.path.join(ROOT, "START_STOP_ORBIT.ps1"), encoding="utf-8") as fh:
            src = fh.read()
        self.assertIn(r".venv\Scripts\python.exe", src)
        self.assertIn('if ($Mode -eq "start")', src)
        self.assertIn("function Invoke-OrbitSetup", src)
        self.assertIn("function Start-OrbitWebots", src)
        self.assertIn('Get-Command code', src)
        self.assertIn('--new-window $root', src)
        self.assertIn('function Show-OrbitMenu', src)

    def test_workspace_enables_mcp_autostart(self):
        with open(os.path.join(ROOT, ".vscode", "settings.json"), encoding="utf-8") as fh:
            settings = json.load(fh)
        self.assertEqual(settings["chat.mcp.autostart"], "newAndOutdated")

    def test_workspace_opens_live_controller_terminal(self):
        with open(os.path.join(ROOT, ".vscode", "tasks.json"), encoding="utf-8") as fh:
            tasks = json.load(fh)["tasks"]
        task = next(t for t in tasks if t["label"] == "ORBIT: Live controller terminal")
        self.assertEqual(task["runOptions"]["runOn"], "folderOpen")
        self.assertTrue(task["isBackground"])
        self.assertEqual(task["presentation"]["reveal"], "always")
        self.assertIn("-Mode", task["args"])
        self.assertIn("logs", task["args"])
        with open(os.path.join(ROOT, "START_STOP_ORBIT.ps1"), encoding="utf-8") as fh:
            src = fh.read()
        self.assertIn('"logs"', src.split("[ValidateSet(", 1)[1].split(")]", 1)[0])
        self.assertIn("function Show-OrbitLiveTerminal", src)
        self.assertIn("[LIVE]", src)
        self.assertIn("$Entry.call.tool", src)
        self.assertIn('$Entry.event -eq "motion"', src)
        self.assertIn("[MOTION]", src)
        self.assertIn("(?i)-Mode\\s+logs", src)

    def test_one_click_stop_is_in_the_same_launcher(self):
        with open(os.path.join(ROOT, "START_STOP_ORBIT.ps1"), encoding="utf-8") as fh:
            src = fh.read()
        self.assertIn('if ($Mode -eq "stop")', src)
        self.assertIn("function Stop-Orbit", src)
        # v1.00 (fix log #53): the stop check follows the configured controller port, not a hard-coded one
        self.assertIn("Get-NetTCPConnection -State Listen -LocalPort $Port", src)
        self.assertNotIn("-LocalPort 1235", src)

    def test_server_start_keeps_the_webots_console(self):
        # fix log #118: the server start launched Webots without --stdout/--stderr, so motor-limit warnings (#106) were
        # lost; every Webots start in the launcher now writes the console to logs\webots\
        with open(os.path.join(ROOT, "START_STOP_ORBIT.ps1"), encoding="utf-8") as fh:
            src = fh.read()
        starts = [line for line in src.splitlines() if "Start-Process -FilePath $exe" in line]
        self.assertTrue(starts)
        for line in starts:
            self.assertIn('"--stdout", "--stderr"', line)
        self.assertIn("-RedirectStandardOutput", src)
        self.assertIn('logs\\webots', src)

    def test_launcher_port_follows_parameter_or_controller_url(self):
        with open(os.path.join(ROOT, "START_STOP_ORBIT.ps1"), encoding="utf-8") as fh:
            src = fh.read()
        self.assertIn("[int]$Port = 0,", src)                       # resolved at run time
        self.assertIn('$PSBoundParameters.ContainsKey("Port")', src)
        self.assertIn("ORBIT_WEBOTS_PORT", src)
        self.assertIn(".orbit_runtime.json", src)                   # the selected port is recorded for discovery
        self.assertIn("Get-FreePort ($Port + 1)", src)              # busy port: next free one, nothing is stopped
        self.assertIn('$env:WEBOTS_CONTROLLER_URL = "tcp://127.0.0.1:$SelectedPort/orbit_nao"', src)
        self.assertIn('"--port=$Port"', src)                        # Webots is started on the same port
        body = src.split("function Invoke-OrbitHealth", 1)[1].split("\nfunction ", 1)[0]
        self.assertIn('Connect("127.0.0.1", $Port)', body)
        self.assertNotIn("1235", body)

    def test_mcp_launcher_is_merged_and_retains_recovery_behavior(self):
        path = os.path.join(ROOT, "START_STOP_ORBIT.ps1")
        with open(path, encoding="utf-8") as fh: src = fh.read()
        self.assertLess(src.index("$probe.Close()"), src.index('$serverStarted = Get-Date'))
        self.assertIn(".orbit_attach_existing", src)
        self.assertIn('"--attach-existing"', src)
        self.assertIn("function Restart-OrbitWebotsForRecovery", src)
        self.assertIn("Test-OrbitWebotsProcess", src)
        self.assertIn("if ($serverExit -ne 75)", src)
        self.assertIn("$maxRecoveryRestarts = 3", src)
        self.assertIn("Set-Content -LiteralPath $recoveryMarker", src)
        self.assertIn("Stop-Process -Id $current.ProcessId -Force", src)
        for obsolete in (
            "orbit.ps1",
            "STOP_ORBIT.ps1",
            os.path.join("tools", "find_webots.ps1"),
            os.path.join("tools", "health_check.ps1"),
            os.path.join("tools", "stop_orbit.ps1"),
            os.path.join("tools", "start_orbit_mcp.ps1"),
        ):
            self.assertFalse(os.path.exists(os.path.join(ROOT, obsolete)), obsolete)

    def test_vscode_entries_point_to_existing_programs(self):
        with open(os.path.join(ROOT, ".vscode", "launch.json"), encoding="utf-8") as f: confs = json.load(f)["configurations"]
        for c in confs:
            if "program" in c: self.assertTrue(os.path.isfile(c["program"].replace("${workspaceFolder}", ROOT)), c["name"])

if __name__ == "__main__": unittest.main()
