# ORBIT ROS Evidence Screenshots

Live screenshots are created by `tools/capture_evidence.py` through the
Webots R2025a Supervisor `exportImage` API. The tool refuses fake sessions and
writes one JSON sidecar under `metadata/<category>/` for every PNG.

The category directories are created automatically on the first capture:

1. Webots environment
2. System architecture
3. Robot execution
4. Task execution
5. Safety and recovery
6. Benchmark results
7. Isaac Sim learning/tutorial evidence only

No screenshot is considered live evidence unless it was exported by Webots and
its sidecar records `source: live Webots Supervisor`.
