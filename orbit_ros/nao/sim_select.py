"""Simulator choice for the NAO session: "webots" (the live house, as an extern controller) or "fake" (in-process stand-in).

ensure_webots_controller() makes Webots' Python `controller` module importable from a normal terminal or VS Code.
"""
from __future__ import annotations

SIMS = ("webots", "fake")

def ensure_webots_controller() -> str | None:
    """v0.14.2: make Webots' Python `controller` module importable, so `--sim webots` works from a normal terminal or VS Code (F5)
    as an extern controller, without Webots' `webots-controller` launcher. Inside Webots (or under the launcher) the module is already
    importable and nothing changes. Otherwise the Webots folder is found as run_extern.py finds it (WEBOTS_HOME in .env or the
    environment, then the usual install folders) and its controller library is put on the paths. Returns the Webots folder, or None
    when nothing had to be done. Raises RuntimeError with the fix when Webots cannot be found."""
    try:
        import controller  # noqa: F401
        return None
    except ImportError:
        pass
    from orbit_ros.env_config import load_env
    from orbit_ros.nao.webots_env import setup_webots
    load_env()
    home = setup_webots()
    try:
        import controller  # noqa: F401
    except ImportError as e:
        raise RuntimeError(f"Webots found at {home}, but its Python controller module cannot be loaded ({e}). Check that this is "
                           "Webots R2027a and that your Python version is one Webots supports.") from e
    print(f"[webots] using Webots at {home} (extern controller): start the NAO house with START_STOP_ORBIT.ps1 -Mode server first")
    return home
