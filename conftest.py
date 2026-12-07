import os, tempfile

# tests never write to the real LLM usage store (logs/llm_usage.db)
os.environ.setdefault("ORBIT_USAGE_DB", os.path.join(tempfile.mkdtemp(prefix="orbit_usage_"), "usage.db"))

pytest_plugins = ("orbit_ros.test_report",)
