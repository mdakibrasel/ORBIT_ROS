# Notes on this screenshot set (live MCP tool sweep, 2026-12-04)

- Images are unedited Webots Supervisor exports; each PNG has a JSON sidecar with the measured robot pose and time.
- In this run the white status text in the top-left corner of the *during* shots (stage events such as `entered_room`)
  was not refreshed before capture, so it can show the pose and route from the start of the task. The JSON sidecar is
  authoritative. Before and after shots were refreshed. Fixed for later runs in `orbit_ros/nao/experiment_shots.py`.
- An earlier partial run, `ABORTED_overlay_label_allcmds_20261204T120707Z`, was stopped because its before/after status
  text described the previous task; it is kept only for transparency and is not used as evidence.
