# Sweep report: `results_live/allcmds_resume_20261207T192526Z`

Summary from the sweep itself:

```json
{
 "total_commands": 103,
 "commands_tested": 37,
 "commands_with_successful_valid_call": 35,
 "without_successful_valid_call": [
  "benchmark_compare",
  "camera",
  "capture_evidence",
  "clean",
  "clean_corners",
  "clean_direction",
  "clean_room",
  "clean_status",
  "coordinate_agents",
  "create_experiment_manifest",
  "debug_view",
  "describe_view",
  "detect_objects",
  "export_session_report",
  "follow_object",
  "get_capabilities",
  "get_map",
  "get_pose",
  "get_robot_health",
  "get_scene_graph",
  "get_status",
  "go_to",
  "go_to_object",
  "go_to_room",
  "greet",
  "house_info",
  "join_tv_watching",
  "list_scenes",
  "look",
  "look_around",
  "look_at_point",
  "mark_landmark",
  "motion_accuracy",
  "motion_stop_status",
  "patrol_rooms",
  "pause_cleaning",
  "plan_tasks",
  "recall_memory",
  "recover_missing_boxes",
  "relocalize_robot",
  "replay_export",
  "resume_cleaning",
  "return_chocolate_box",
  "return_to_start",
  "robot_diagnostics",
  "room_snapshot",
  "run_plan",
  "safe_home",
  "safe_patrol",
  "scan_obstacles",
  "search_visible_object",
  "set_led",
  "side_step",
  "spatial_evidence",
  "speak_status",
  "system_diagnostics",
  "task_certificate",
  "task_memory",
  "tour_house",
  "turn",
  "turn_to_object",
  "validate_evidence",
  "verify_cleaning",
  "verify_task",
  "wait_for_object",
  "walk_backward",
  "walk_forward",
  "wave"
 ],
 "missing": [
  "benchmark_compare",
  "camera",
  "capture_evidence",
  "clean",
  "clean_corners",
  "clean_direction",
  "clean_room",
  "clean_status",
  "coordinate_agents",
  "create_experiment_manifest",
  "debug_view",
  "describe_view",
  "detect_objects",
  "export_session_report",
  "follow_object",
  "get_capabilities",
  "get_map",
  "get_pose",
  "get_robot_health",
  "get_scene_graph",
  "get_status",
  "go_to",
  "go_to_object",
  "go_to_room",
  "greet",
  "house_info",
  "join_tv_watching",
  "list_scenes",
  "look",
  "look_around",
  "look_at_point",
  "mark_landmark",
  "motion_accuracy",
  "motion_stop_status",
  "patrol_rooms",
  "pause_cleaning",
  "plan_tasks",
  "recall_memory",
  "relocalize_robot",
  "replay_export",
  "resume_cleaning",
  "return_to_start",
  "robot_diagnostics",
  "room_snapshot",
  "run_plan",
  "safe_home",
  "safe_patrol",
  "scan_obstacles",
  "search_visible_object",
  "set_led",
  "side_step",
  "spatial_evidence",
  "speak_status",
  "system_diagnostics",
  "task_certificate",
  "task_memory",
  "tour_house",
  "turn",
  "turn_to_object",
  "validate_evidence",
  "verify_cleaning",
  "verify_task",
  "wait_for_object",
  "walk_backward",
  "walk_forward",
  "wave"
 ],
 "valid_calls": 38,
 "invalid_calls": 11,
 "verify_checks": 2,
 "failed_verify_checks": [],
 "call_failures_exceptions": [
  "set_no_go_zone"
 ]
}
```

Commands: 37; valid calls 38 (ok 35); invalid inputs 11 (handled 11); state checks 2 (failed 0).

| # | Command | Valid ok / total | Invalid handled / total |
|---|---|---|---|
| 1 | `load_scene` | 1/1 | 0/0 |
| 2 | `connection_status` | 1/1 | 0/0 |
| 3 | `clean_house` | 1/1 | 0/0 |
| 4 | `validate_plan` | 1/1 | 1/1 |
| 5 | `preview_task` | 1/1 | 0/0 |
| 6 | `execute_plan` | 1/1 | 1/1 |
| 7 | `plan_and_execute` | 1/1 | 1/1 |
| 8 | `get_joint_positions` | 1/1 | 0/0 |
| 9 | `dance` | 1/1 | 0/0 |
| 10 | `tai_chi` | 1/1 | 0/0 |
| 11 | `sit_down` | 1/1 | 0/0 |
| 12 | `stand_up` | 1/2 | 0/0 |
| 13 | `smooth_motion` | 1/1 | 1/1 |
| 14 | `move_joints` | 1/1 | 1/1 |
| 15 | `reach_point` | 1/1 | 1/1 |
| 16 | `test_grasp` | 1/1 | 0/0 |
| 17 | `object_locations` | 1/1 | 0/0 |
| 18 | `go_to_table` | 1/1 | 1/1 |
| 19 | `choose_box_colour` | 1/1 | 0/0 |
| 20 | `transfer_chocolate_box` | 1/1 | 1/1 |
| 21 | `return_chocolate_box` | 0/1 | 0/0 |
| 22 | `recover_missing_boxes` | 0/1 | 0/0 |
| 23 | `visit_tables` | 1/1 | 1/1 |
| 24 | `start_task` | 1/1 | 0/0 |
| 25 | `cancel_task` | 1/1 | 0/0 |
| 26 | `get_task_status` | 1/1 | 0/0 |
| 27 | `resume_task` | 1/1 | 0/0 |
| 28 | `set_no_go_zone` | 1/1 | 1/1 |
| 29 | `lie_down` | 1/1 | 0/0 |
| 30 | `stop_robot` | 1/1 | 0/0 |
| 31 | `human_await` | 1/1 | 0/0 |
| 32 | `go_to_station` | 1/1 | 0/0 |
| 33 | `dock_status` | 1/1 | 0/0 |
| 34 | `search_github` | 1/1 | 1/1 |
| 35 | `search_arxiv` | 1/1 | 0/0 |
| 36 | `search_crossref` | 1/1 | 0/0 |
| 37 | `generate_research_report` | 1/1 | 0/0 |

## Valid calls that did not succeed

- `return_chocolate_box` {"colour": "red", "experimental": true}: status `failed`, error `None`; reply: `{"status": "failed", "message": "opposing finger contacts with the chocolate box were not detected", "data": {"finger_contacts": [], "box_target_robot_frame_m": [0.23, -0.124, 0.069], "box_after_approach_robot_frame_m": [0.231, -0.122, 0.069], "box_in_robot_frame_m": [0.207, -0.101, 0.069], "hand_in`
- `recover_missing_boxes` {"table": 1, "experimental": true}: status `failed`, error `None`; reply: `{"status": "failed", "message": "table 1: 1 box(es) missing; recovered: none", "data": {"recovered": [{"object": "red box of table 1", "measured_table": 3, "remembered_table": 3, "camera_count_on_table": 0, "measured_count_on_table": 0, "placed_on": "its original position", "status": "failed", "mess`
- `stand_up` {}: status `failed`, error `None`; reply: `{"status": "failed", "message": "could not get up: sit up ended lying back instead of sitting; getting up from the back is not solved for this model (8 live roll and sit-up trials on 2026-12-04 ended flat on the back): reset the robot with load_scene", "data": {"duration_s": 4.2, "max_tilt_deg": 109`

## Invalid inputs that were not rejected

- none

## Invalid inputs and how each was handled

- `validate_plan` {"plan": {"goal": "x", "feasible": true, "steps": [{"id": "s1", "tool": "teleport", "args": {}}]}} (UNKNOWN_TOOL): ok
- `execute_plan` {"plan": {"goal": "x", "feasible": true, "steps": [{"id": "s1", "tool": "teleport", "args": {}}]}} (rejected, no motion): rejected
- `plan_and_execute` {"instruction": "fly to the moon"} (infeasible -> refuse): refused
- `smooth_motion` {"motion": "moonwalk", "experimental": true} (unknown motion): rejected
- `move_joints` {"targets": {}, "duration_s": 1.5, "experimental": true} (empty targets): rejected
- `reach_point` {"x": 1, "y": 1, "z": 9, "experimental": true} (out of reach): rejected
- `go_to_table` {"table": 9} (no table 9): rejected
- `transfer_chocolate_box` {"colour": "black", "from_table": 1, "to_table": 3, "experimental": true} (no black box): rejected
- `visit_tables` {"route": [7]} (no table 7): rejected
- `set_no_go_zone` {"x": "a", "y": 3.1} (bad x type): ValueError: x, y and radius must be numbers (metres)
- `search_github` {"query": ""} (empty query): error

## State checks

- `object_locations` (red box home again): status `ok`; `{"status": "ok", "message": "chocolate box locations (measured now, compared with memory)", "data": {"boxes": [{"object": "red box of table 1", "measured": {"table": 3, "xy": [3.217, 4.672], "upright"`
- `stop_robot` (motion refused after stop): status `None`; `{"motion_after_stop": {"status": "rejected", "message": "robot is stopped (load_scene restarts it); the robot has fallen: call stand_up first", "data": null}}`
