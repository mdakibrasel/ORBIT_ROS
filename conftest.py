import os, sys, tempfile

# the clients and utilities in scripts/ are imported by their tests as top-level modules
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "scripts"))

# tests never write to the real LLM usage store (logs/llm_usage.db)
os.environ.setdefault("ORBIT_USAGE_DB", os.path.join(tempfile.mkdtemp(prefix="orbit_usage_"), "usage.db"))
# nor to the live dashboard feed (logs/live, orbit_ros/live_status.py)
os.environ.setdefault("ORBIT_LIVE_DIR", tempfile.mkdtemp(prefix="orbit_live_"))
# nor write session audit logs or robot memories into results_mcp/ (fake-simulator runs mixed with live evidence there)
os.environ.setdefault("ORBIT_SESSION_LOG_DIR", tempfile.mkdtemp(prefix="orbit_sessions_"))
# and never start the automatic evidence generator (its tests call it directly with temporary folders)
os.environ.setdefault("ORBIT_AUTO_EVIDENCE", "0")

pytest_plugins = ("orbit_ros.test_report",)
