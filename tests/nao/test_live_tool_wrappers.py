"""Live experiment scripts that wrap HomeDock.publish must accept every argument the real method takes (fix log #113: the
9 Dec charging_cycle run crashed in HomeDock.stop() -> publish(phase="closed") after all five stages, before its JSON
evidence was written, because the script's wrapper took only `self`). Static check of the scripts; nothing runs live."""
import ast
import glob
import inspect
import os
import unittest

from orbit_ros.nao import home_dock

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


def publish_wrappers():
    """(script, FunctionDef) for every function a tools/ script assigns to HomeDock.publish."""
    out = []
    for path in glob.glob(os.path.join(ROOT, "tools", "**", "*.py"), recursive=True):
        tree = ast.parse(open(path, encoding="utf-8").read(), path)
        funcs = {n.name: n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef)}
        for node in ast.walk(tree):
            if (isinstance(node, ast.Assign) and len(node.targets) == 1 and isinstance(node.targets[0], ast.Attribute)
                    and node.targets[0].attr == "publish" and isinstance(node.value, ast.Name)
                    and node.value.id in funcs):
                out.append((os.path.relpath(path, ROOT), funcs[node.value.id]))
    return out


class PublishWrapperTest(unittest.TestCase):
    def test_wrappers_accept_the_real_signature(self):
        real = [p for p in inspect.signature(home_dock.HomeDock.publish).parameters if p != "self"]
        wrappers = publish_wrappers()
        self.assertTrue(wrappers)                     # charging_cycle_live.py and station_cycle_live.py wrap it
        for script, fn in wrappers:
            names = {a.arg for a in fn.args.args + fn.args.kwonlyargs}
            ok = fn.args.kwarg is not None or all(p in names for p in real)
            self.assertTrue(ok, f"{script}: {fn.name}() does not accept {real}")

    def test_stop_passes_phase(self):
        # the call that crashed the old wrapper is still there, so the check above is not vacuous
        self.assertIn('publish(phase="closed")', inspect.getsource(home_dock.HomeDock.stop))


if __name__ == "__main__":
    unittest.main()
