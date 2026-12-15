# ORBIT ROS evidence index

Copies of genuine experiment outputs (Webots Supervisor exports, NAO camera frames, plots of logged measurements, logs). Each copy is byte-identical to the source listed (sha256 prefix given). Built by `python tools/build_evidence.py`; the originals stay where they are. Images are kept in the central screenshot folder (`screenshots/<category>/`, named `<run UTC time>_<name>`); logs and other records are kept here in `evidence/`. Paths are relative to the project root.


## Environment and dock

| File | Shows | Evidence | Source | sha256 |
|---|---|---|---|---|
| `screenshots/01_Webots_Environment/20261204T174149Z_house_exterior_west_facade.png` | The simulated house from outside: west facade with the main entrance and the kitchen window (Webots export). | live screenshot | `results_experiments/house_views_door_window_station_20261204T174149Z/exterior_west_facade.png` | `60bbc86274ab41f0` |
| `screenshots/01_Webots_Environment/20261204T174149Z_house_living_room_from_entrance.png` | Living room seen from inside near the entrance. | live screenshot | `results_experiments/house_views_door_window_station_20261204T174149Z/interior_entrance_from_living_room.png` | `1e79fada01a63799` |
| `screenshots/01_Webots_Environment/20261205T043702Z_nao_docked_start_overview.png` | NAO at its world start pose, standing on the charging dock (no teleport; start pose from the world file). | live screenshot | `results_experiments/dock_start_verify_20261205T043702Z/dock_overview.png` | `f21955460c385c4b` |
| `screenshots/01_Webots_Environment/20261205T043702Z_nao_docked_feet_on_slab_side.png` | Side view of the docked feet: soles rest on the 3.6 mm deck slab without clipping. | live screenshot | `results_experiments/dock_start_verify_20261205T043702Z/feet_side.png` | `64e2705b1581f7ea` |
| `screenshots/01_Webots_Environment/20261205T163913Z_nao_docked_start_current_build.png` | Docked start on the final build (evidence capture run of 5 Dec 2026). | live screenshot | `results_experiments/evidence_capture_20261205T163913Z/dock_start_wide.png` | `29bc213e11869ba5` |
| `screenshots/01_Webots_Environment/20261205T164411Z_nao_docked_start_side_view.png` | Docked start, side view (final build). | live screenshot | `results_experiments/evidence_capture_20261205T164411Z/dock_start_side.png` | `a2ec4700e0a0647a` |

## Walking and navigation

| File | Shows | Evidence | Source | sha256 |
|---|---|---|---|---|
| `screenshots/06_Benchmark_Results/20261205T015942Z_planned_vs_travelled_paths.png` | Planned A* route against the Supervisor-measured path for live go_to_room walks (plot of logged poses). | plot of live data | `results/graphs/navigation/planned_vs_travelled.png` | `80810ad4ad670f6e` |
| `screenshots/06_Benchmark_Results/20261205T090812Z_go_to_room_kitchen_path_map.png` | Report Figure 4.1: live walk living room -> kitchen, planned 3.21 m vs walked 3.04 m, 34 motions. | plot of live data | `docs/report/figures/nav_kitchen_map.png` | `4d3446c609b1c592` |
| `screenshots/03_Robot_Execution/20261205T063352Z_navigate_kitchen_camera_t08s.png` | NAO walking to the kitchen, 8 s into the walk (display camera after the viewpoint fix). | live screenshot | `results_experiments/camera_after_20261205T063352Z/screenshots/camera_after_navigate_kitchen_02_t8s.png` | `84ba95d4a3882bc1` |
| `screenshots/03_Robot_Execution/20261205T063352Z_navigate_kitchen_camera_end.png` | End of the same walk: robot in the kitchen. | live screenshot | `results_experiments/camera_after_20261205T063352Z/screenshots/camera_after_navigate_kitchen_end.png` | `2ad1fe1b9504a81e` |
| `screenshots/03_Robot_Execution/20261204T135550Z_tour_house_entered_room.png` | tour_house: robot entering a room during the house tour (sweep retest 4 Dec 2026). | live screenshot | `results_experiments/retest_20261204T132626Z/screenshots/retest_20261204T132626Z_T005_tour_house_015_entered_room_20261204T135550Z.png` | `ffae19d4f5c4432c` |

## Obstacles and safety

| File | Shows | Evidence | Source | sha256 |
|---|---|---|---|---|
| `screenshots/06_Benchmark_Results/20261205T163913Z_unmapped_obstacle_path.png` | Unmapped 0.3 m box placed in the living-room/kitchen doorway (the only way in): the floor camera saw it at 0.69 m, the robot stopped 0.85 m from it without touching it and reported no safe path (status rejected). | plot of live data | `results_experiments/evidence_capture_20261205T163913Z/unmapped_obstacle_path.png` | `f67c7000526a242e` |
| `screenshots/06_Benchmark_Results/20261205T164411Z_unmapped_obstacle_detour_path.png` | Unmapped 0.3 m box placed 2.2 m along the route, just inside the kitchen: the camera saw it at (4.94, 5.17), the robot stopped 1.27 m from it (box moved 0.0 m) and reported no safe path (rejected). It did not plan a detour, although free floor exists on both sides: the planner's clearance around an unmapped sighting is conservative. Detour behaviour is therefore NOT demonstrated. | plot of live data | `results_experiments/evidence_capture_20261205T164411Z/unmapped_obstacle_detour_path.png` | `d1c757e573ed9e61` |
| `screenshots/05_Safety_and_Recovery/20261205T164411Z_unmapped_obstacle_detour_overhead_after.png` | Overhead view after the kitchen-obstacle walk. | live screenshot | `results_experiments/evidence_capture_20261205T164411Z/unmapped_obstacle_detour_overhead_after.png` | `aef5e02eed9fc4c3` |
| `screenshots/06_Benchmark_Results/20261205T164411Z_no_go_zone_detour_path.png` | 0.3 m no-go zone 2.2 m along the route, inside the kitchen: rejected with no safe path, 0 motions (minimum distance to the zone centre 1.96 m). No detour demonstrated. | plot of live data | `results_experiments/evidence_capture_20261205T164411Z/no_go_zone_detour_path.png` | `d9d5d53d0387935d` |
| `evidence/03_obstacles_and_safety/evidence_capture_detour_summary.json` | Results of the two kitchen scenarios (tool replies, minimum distances). | live log | `results_experiments/evidence_capture_20261205T164411Z/summary.json` | `45429bc8c0ea172d` |
| `screenshots/05_Safety_and_Recovery/20261205T163913Z_unmapped_obstacle_overhead_before.png` | Overhead view before the walk: robot on the dock, orange box on the route. | live screenshot | `results_experiments/evidence_capture_20261205T163913Z/unmapped_obstacle_overhead_before.png` | `b9ab7fb7de91b091` |
| `screenshots/05_Safety_and_Recovery/20261205T163913Z_unmapped_obstacle_overhead_after.png` | Overhead view after the walk. | live screenshot | `results_experiments/evidence_capture_20261205T163913Z/unmapped_obstacle_overhead_after.png` | `ab8695deefeafede` |
| `screenshots/06_Benchmark_Results/20261205T163913Z_no_go_zone_path.png` | 0.4 m no-go zone placed in the doorway (the only way in): the planner found no route avoiding it and the robot did not move (0 motions). | plot of live data | `results_experiments/evidence_capture_20261205T163913Z/no_go_zone_path.png` | `7938257df7844e47` |
| `screenshots/05_Safety_and_Recovery/20261205T163913Z_no_go_zone_overhead_after.png` | Overhead view after the no-go-zone walk. | live screenshot | `results_experiments/evidence_capture_20261205T163913Z/no_go_zone_overhead_after.png` | `467448d320c1b91b` |
| `evidence/03_obstacles_and_safety/evidence_capture_summary.json` | Results of the evidence capture run: tool replies, path samples, distances, stop-latch and argument-validation replies. | live log | `results_experiments/evidence_capture_20261205T163913Z/summary.json` | `13994015c6fa16e3` |
| `screenshots/05_Safety_and_Recovery/20261204T145751Z_brush_collision_before_fix.png` | Before fix #23: end of a living-room clean with the old brush attachment. | live screenshot (before fix) | `results_experiments/brush_before_room_20261204T145751Z/screenshots/brush_before_clean_living_room_end.png` | `fab5909662296979` |
| `screenshots/05_Safety_and_Recovery/20261204T152353Z_brush_collision_after_fix_house.png` | After fix #23: full-house quick clean with the brush placed every step (0 jumps, 0 overlaps in summary.json). | live screenshot | `results_experiments/brush_after_house_20261204T152353Z/screenshots/brush_after_clean_house_end.png` | `c542073449afd1a3` |

## Grasp and transfer

| File | Shows | Evidence | Source | sha256 |
|---|---|---|---|---|
| `screenshots/04_Task_Execution/20261205T060731Z_transfer_red_1to3_a_before.png` | Matrix 4, red box table 1 -> 3: before the task. | live screenshot | `results_experiments/matrix_before_grasp_fix_20261205T060708Z/screenshots/matrix_before_grasp_fix_20261205T060708Z_T001_transfer_chocolate_box_red_1_3_000_before_20261205T060731Z.png` | `86da1bf7e7a59cca` |
| `screenshots/04_Task_Execution/20261205T061040Z_transfer_red_1to3_b_at_source_table.png` | Robot settled in front of table 1. | live screenshot | `results_experiments/matrix_before_grasp_fix_20261205T060708Z/screenshots/matrix_before_grasp_fix_20261205T060708Z_T001_transfer_chocolate_box_red_1_3_001_at_source_table_20261205T061040Z.png` | `a434530bcf223192` |
| `screenshots/04_Task_Execution/20261205T061150Z_transfer_red_1to3_c_grasp_lifted.png` | Box pinched between the fingers and lifted. | live screenshot | `results_experiments/matrix_before_grasp_fix_20261205T060708Z/screenshots/matrix_before_grasp_fix_20261205T060708Z_T001_transfer_chocolate_box_red_1_3_002_grasp_lifted_20261205T061150Z.png` | `082794cb9ba19967` |
| `screenshots/04_Task_Execution/20261205T061657Z_transfer_red_1to3_d_at_destination.png` | Robot at table 3 carrying the box. | live screenshot | `results_experiments/matrix_before_grasp_fix_20261205T060708Z/screenshots/matrix_before_grasp_fix_20261205T060708Z_T001_transfer_chocolate_box_red_1_3_004_at_destination_table_20261205T061657Z.png` | `83514f63cdfebc4c` |
| `screenshots/04_Task_Execution/20261205T061830Z_transfer_red_1to3_e_placed.png` | Box placed on table 3 (placement error 0.1 mm in matrix_results.log). | live screenshot | `results_experiments/matrix_before_grasp_fix_20261205T060708Z/screenshots/matrix_before_grasp_fix_20261205T060708Z_T001_transfer_chocolate_box_red_1_3_005_after_ok_20261205T061830Z.png` | `0632346c0633b73c` |
| `screenshots/04_Task_Execution/20261205T072247Z_transfer_green_3to4_placed.png` | Green box placed on table 4 (0.1 mm). | live screenshot | `results_experiments/matrix_before_grasp_fix_20261205T060708Z/screenshots/matrix_before_grasp_fix_20261205T060708Z_T007_transfer_chocolate_box_green_3_4_048_after_ok_20261205T072247Z.png` | `818f056ee5292ae4` |
| `evidence/04_grasp_and_transfer/matrix4_results.log` | Log of all 8 transfers and returns after the fixes (8/8 ok, 0.1-7.5 mm). | live log | `results_experiments/matrix_before_grasp_fix_20261205T060708Z/matrix_results.log` | `01b5eae9fccf8c71` |
| `evidence/04_grasp_and_transfer/settle_retry_check_results.log` | Live check after fix #49 (6 entries): red 1->3 ok twice (0.1, 2.9 mm), red return ok once; one return failed (camera did not confirm the box, #50), one transfer stopped on a turn that did not rotate (#51); the settle retry was not triggered. | live log | `results_experiments/matrix_settle_retry_20261205/matrix_results.log` | `db5e9bc9edaa8446` |
| `screenshots/06_Benchmark_Results/20261205T015939Z_matrix3_outcomes_before_fixes.png` | Matrix 3 (before the fixes): outcome by failure group. | plot of live data (before fix) | `results/graphs/manipulation/transfer_matrix3_outcomes.png` | `e1bd4e903b926d72` |
| `screenshots/04_Task_Execution/20261205T163913Z_colour_detection_robot_at_table1.png` | Robot in front of table 1 for the colour selection. | live screenshot | `results_experiments/evidence_capture_20261205T163913Z/table1_robot_at_table.png` | `a1ad1b257c3f66f3` |
| `screenshots/04_Task_Execution/20261205T163913Z_colour_detection_table1_camera.png` | NAO top-camera frame at table 1: six coloured boxes; choose_box_colour selected the red one by colour segmentation (bbox in summary.json). The optional YOLO detector found 0 objects in this frame. | live camera frame | `results_experiments/evidence_capture_20261205T163913Z/table1_nao_top_camera.png` | `96c75df549432fe5` |

## Cleaning and coverage

| File | Shows | Evidence | Source | sha256 |
|---|---|---|---|---|
| `screenshots/06_Benchmark_Results/20261206T040532Z_coverage_four_rooms_live.png` | Report Figure 7.2: live coverage maps of the four rooms (95.5-97.9 %). | plot of live data | `docs/report/figures/coverage_rooms.png` | `0ad2c5d73d071b50` |
| `screenshots/06_Benchmark_Results/20261205T095640Z_coverage_whole_house_live.png` | Live whole-house clean in one clean_house call: 95.6 % (1142/1195 cells), 291 min. | plot of live data | `results_experiments/coverage_after_live_webots_20261205T095640Z/house_map.png` | `bc242b41f9a5d136` |
| `evidence/05_cleaning_and_coverage/coverage_whole_house_live_results.json` | Results of the live bedroom, bathroom and whole-house runs. | live log | `results_experiments/coverage_after_live_webots_20261205T095640Z/results.json` | `075c0bd56f1beec4` |
| `screenshots/04_Task_Execution/20261205T043904Z_coverage_kinematic_before.png` | Kinematic model, full pattern, before the coverage changes (94.1 % house). | offline (kinematic model) | `results_experiments/coverage_before_fake_20261205T043904Z/house_map.png` | `9e1b82bbb6b7ba6e` |
| `screenshots/04_Task_Execution/20261205T045633Z_coverage_kinematic_after.png` | Kinematic model, full pattern, after the coverage changes (96.1 % house). | offline (kinematic model) | `results_experiments/coverage_after5_fake_20261205T045633Z/house_map.png` | `2ef6b3af8d2c1291` |
| `screenshots/04_Task_Execution/20261205T063352Z_clean_stroke_camera.png` | A cleaning stroke with the brush plate under the robot. | live screenshot | `results_experiments/camera_after_20261205T063352Z/screenshots/camera_after_clean_stroke_end.png` | `c6c3f3b94689785a` |

## Camera and perception

| File | Shows | Evidence | Source | sha256 |
|---|---|---|---|---|
| `screenshots/03_Robot_Execution/20261205T163913Z_nao_top_camera_from_dock.png` | The NAO's own top camera frame from the dock (raw Webots camera image). | live camera frame | `results_experiments/evidence_capture_20261205T163913Z/dock_start_nao_top_camera.png` | `779b6ba12f801eb2` |
| `screenshots/03_Robot_Execution/20261205T063352Z_display_camera_table_approach_t16s.png` | Display camera tracking the robot during a table approach (after fix #43: robot in view in 100 % of samples). | live screenshot | `results_experiments/camera_after_20261205T063352Z/screenshots/camera_after_approach_table_1_03_t16s.png` | `d6b33c80a9b80059` |
| `screenshots/03_Robot_Execution/20261205T060642Z_display_camera_before_fix_t16s.png` | Same moment before fix #43, for comparison. | live screenshot (before fix) | `results_experiments/camera_after_20261205T060642Z/screenshots/camera_after_approach_table_1_03_t16s.png` | `d10a8f50c0801bdd` |
| `screenshots/06_Benchmark_Results/20261205T015940Z_lighting_walls_before_after.png` | Wall lighting metrics before and after fix #28 (from 16 wall-facing live views). | plot of live data | `results/graphs/perception/walls_before_after.png` | `61675a115dca1ce9` |

## Dock leds and monitor

| File | Shows | Evidence | Source | sha256 |
|---|---|---|---|---|
| `screenshots/01_Webots_Environment/20261205T055337Z_dock_state_charging.png` | Dock lighting: charging (cyan/blue/purple flow). | live screenshot | `results_experiments/dock_rgb_20261205T055337Z/charging_a_front.png` | `eca5635d7131e412` |
| `screenshots/01_Webots_Environment/20261205T055337Z_dock_state_full.png` | Dock lighting: full (steady green). | live screenshot | `results_experiments/dock_rgb_20261205T055337Z/full_a_front.png` | `69f1eda47f664697` |
| `screenshots/01_Webots_Environment/20261205T055337Z_dock_state_task_received.png` | Dock lighting: task received. | live screenshot | `results_experiments/dock_rgb_20261205T055337Z/task_received_a_front.png` | `1b30c3e70aad99f0` |
| `screenshots/01_Webots_Environment/20261205T055337Z_dock_state_standby.png` | Dock lighting: standby. | live screenshot | `results_experiments/dock_rgb_20261205T055337Z/standby_a_front.png` | `81245df282422744` |
| `screenshots/01_Webots_Environment/20261205T055337Z_dock_state_error.png` | Dock lighting: error (red pulse). | live screenshot | `results_experiments/dock_rgb_20261205T055337Z/error_a_front.png` | `47f51a4bb9264121` |
| `screenshots/01_Webots_Environment/20261205T054352Z_station_monitor_charging.png` | Wall monitor while charging at the start of the station cycle. | live screenshot | `results_experiments/station_cycle_20261205T054352Z/01_charging_monitor.png` | `62cc56fb70707cee` |
| `screenshots/01_Webots_Environment/20261205T054352Z_station_monitor_task_done.png` | Monitor after the kitchen task. | live screenshot | `results_experiments/station_cycle_20261205T054352Z/02_task_done_monitor.png` | `6cb3517b7ac26ac9` |
| `screenshots/01_Webots_Environment/20261205T054352Z_station_monitor_charging_again.png` | Monitor after the automatic return: charging again. | live screenshot | `results_experiments/station_cycle_20261205T054352Z/03_charging_again_monitor.png` | `20c53f394f0d9cf2` |
| `evidence/07_dock_leds_and_monitor/station_cycle_summary.json` | Station cycle result (returned_and_charging: true). | live log | `results_experiments/station_cycle_20261205T054352Z/summary.json` | `2d5e3e78be837268` |
| `screenshots/06_Benchmark_Results/20261205T015941Z_dock_workflow_timeline.png` | Battery and dock state over a live dock workflow. | plot of live data | `results/graphs/performance/dock_workflow_timeline.png` | `5ca15f99e2512e7d` |
| `screenshots/01_Webots_Environment/20261205T221457Z_dock_anim_charging.gif` | Animated dock lights, charging: gradient, radial wave, inner comets (frames 0.06 s apart). | live frame sequence | `results_experiments/dock_led_anim_20261205T221457Z/film_charging.gif` | `b5a296323f6add50` |
| `screenshots/01_Webots_Environment/20261205T221457Z_dock_anim_full.gif` | Charging -> full: completion pulse, then steady green. | live frame sequence | `results_experiments/dock_led_anim_20261205T221457Z/film_full.gif` | `03d791e9d6d49830` |
| `screenshots/01_Webots_Environment/20261205T221457Z_dock_anim_error.gif` | Error: soft red pulse. | live frame sequence | `results_experiments/dock_led_anim_20261205T221457Z/film_error.gif` | `52ee3a6bcf0289a6` |
| `screenshots/01_Webots_Environment/20261205T221457Z_dock_anim_standby.gif` | Idle/standby: dim blue, slow glide. | live frame sequence | `results_experiments/dock_led_anim_20261205T221457Z/film_standby.gif` | `d2b09f8ad0050593` |
| `screenshots/01_Webots_Environment/20261205T221457Z_dock_anim_real_left.png` | Robot moved off the dock: real state undocked, lights back to idle blue. | live screenshot | `results_experiments/dock_led_anim_20261205T221457Z/real_left_high.png` | `17fe7098c9f2aeaa` |
| `screenshots/01_Webots_Environment/20261205T221457Z_dock_anim_after_reset.png` | Dock lights after a simulation reset. | live screenshot | `results_experiments/dock_led_anim_20261205T221457Z/after_reset_front.png` | `512a30895c4eb9d7` |
| `evidence/07_dock_leds_and_monitor/dock_anim_summary.json` | Measured LED animation: states, transitions, per-step change, real dock, reset. | live log | `results_experiments/dock_led_anim_20261205T221457Z/summary.json` | `b2858b3376127101` |

## Motion and routines

| File | Shows | Evidence | Source | sha256 |
|---|---|---|---|---|
| `screenshots/03_Robot_Execution/20261205T015343Z_dance_after.png` | After the dance routine (status ok, upright). | live screenshot | `results_experiments/videotest_20261205T015308Z/screenshots/videotest_20261205T015308Z_T001_dance_001_after_ok_20261205T015343Z.png` | `9028e778a03619f1` |
| `screenshots/06_Benchmark_Results/20261205T015940Z_tai_chi_support_margin.png` | Centre of mass vs support polygon during tai chi (logged live). | plot of live data | `results/graphs/motion/taichi_support_margin.png` | `f402213f5e7af985` |
| `screenshots/03_Robot_Execution/20261204T123156Z_sit_down_after.png` | Robot in the sitting (crouch) posture. | live screenshot | `results_experiments/allcmds_20261204T121207Z/screenshots/allcmds_20261204T121207Z_T024_sit_down_050_after_ok_20261204T123156Z.png` | `9f7ec0d5d2bf7562` |
| `screenshots/03_Robot_Execution/20261204T130200Z_lie_down_after.png` | Robot lying on its back after lie_down. | live screenshot | `results_experiments/allcmds_20261204T121207Z/screenshots/allcmds_20261204T121207Z_T033_lie_down_079_after_ok_20261204T130200Z.png` | `077efa5a1019958a` |
| `evidence/08_motion_and_routines/getup_from_back_search_trials.jsonl` | Live search for a get-up-from-back motion (fix log #20): 8 roll/sit-up candidates, all ended on the back. | live log | `results_experiments/getup_back_search_20261205/trials.jsonl` | `b737dcd5b28ad7ce` |
| `evidence/08_motion_and_routines/getup_from_back_diagnosis.json` | Per-keyframe torso orientation, joint tracking and torque saturation for 3 get-up candidates: joints reach their targets, torso stays flat (root cause of fix log #20). | live log | `results_experiments/getup_back_search_20261205/diagnosis.json` | `432ad016614d6c5a` |

## Language and llm

| File | Shows | Evidence | Source | sha256 |
|---|---|---|---|---|
| `evidence/09_language_and_llm/cost_trials.jsonl` | 36 stepwise/auto trials with tokens, latency, success, answers (incl. Bengali T6). | live log | `results_experiments/cost_20261205/trials.jsonl` | `b1d1a6621db1df05` |
| `evidence/09_language_and_llm/cost_trials_meta.json` | Model, provider and task list of the cost run. | live log | `results_experiments/cost_20261205/meta.json` | `c97c469a3c6adb2d` |
| `evidence/09_language_and_llm/cost_completion_trials.jsonl` | Rerun of the trials that hit the Groq quota. | live log | `results_experiments/cost_20261205_completion/trials.jsonl` | `6d36f6dd4146b51a` |
| `evidence/09_language_and_llm/cost_completion_retry1_trials.jsonl` | Retry 1 of the quota-refused trials (2 valid, 5 refused again, all kept). | live log | `results_experiments/cost_20261205_completion_retry1/trials.jsonl` | `c549fc14e5abd5cc` |
| `evidence/09_language_and_llm/cost_completion_retry2_trials.jsonl` | Retry 2 with three API keys and failover: the last 5 trials, all valid (key per trial recorded). | live log | `results_experiments/cost_20261205_completion_retry2/trials.jsonl` | `734330b3e08408a3` |
| `evidence/09_language_and_llm/cost_ATTEMPTS.md` | Every completion attempt, its outcome and validation; source of the report's cost table (tools/cost_table.py). | live log | `results_experiments/cost_20261205_completion/ATTEMPTS.md` | `23449badbc10d34d` |
| `evidence/09_language_and_llm/terminal_monitor_live_failover.txt` | Live orbit_chat terminal output: provider, model, port, per-key quota, key failover groq#1 -> #2 -> #3, tool progress, run summaries llm_calls=2, key_switches=2 (fix log #64, which names the file ...040249Z, one second later than the file on disk). | live log | `results_live/monitor_live_20261206T040248Z.txt` | `43e16d815bde4661` |

## Camera and perception

| File | Shows | Evidence | Source | sha256 |
|---|---|---|---|---|
| `evidence/06_camera_and_perception/camera_free_live_summary.json` | Live: tracking framing (1952/1952 samples left of the overlays), free mode (ORBIT moved the view 0.0 m), real mouse messages, follow again (fix log #61, #62). | live log | `results_experiments/camera_free_20261206T033600Z/summary.json` | `a7b9bcdb0375ae67` |
| `screenshots/03_Robot_Execution/20261206T033855Z_camera_tracking_kitchen.png` | Display camera tracking the robot in the kitchen after the framing fix (#61). | live screenshot | `screenshots/03_Robot_Execution/20261206T033855409200Z_cam_track_kitchen_snapshot.png` | `57831496aaf43f50` |
| `screenshots/03_Robot_Execution/20261206T034150Z_camera_free_after_mouse.png` | Free camera after the test's posted mouse drags and wheel: Webots' own mouse handling moved the view (here close into a plant); ORBIT did not move it back (#62). | live screenshot | `screenshots/03_Robot_Execution/20261206T034150663000Z_cam_free_after_mouse_snapshot.png` | `363f3b785afa4341` |
| `evidence/06_camera_and_perception/zoom_live_summary.json` | Live zoom checks: centre and cursor-centred zoom in/out, limits, user view respected (19/19, fix log #56-58). | live log | `results_experiments/zoom_20261206T014245Z/summary.json` | `e4c0fcb49ad6f7df` |
| `screenshots/03_Robot_Execution/20261206T014326Z_zoom_cursor_done.png` | View after the cursor-centred zooms. | live screenshot | `screenshots/03_Robot_Execution/20261206T014326799100Z_zoom_cursor_done_snapshot.png` | `ca0b14ec39869c30` |

## Dock leds and monitor

| File | Shows | Evidence | Source | sha256 |
|---|---|---|---|---|
| `evidence/07_dock_leds_and_monitor/dashboard_live_summary.json` | Live dock dashboard test on the original 0.40 x 0.25 m, 512 x 320 monitor (tools/live/dashboard_live.py, fix log #74, #75): customData received by the station in each state and 15/15 checks. | live log | `results_experiments/dashboard_20261207T191957Z/summary.json` | `584f9525b13fffb6` |
| `screenshots/01_Webots_Environment/20261207T191957Z_dashboard_charging.png` | Dashboard while docked and charging: battery, ETA, system status, regression result, MCP tool list. | live screenshot | `results_experiments/dashboard_20261207T191957Z/monitor_charging.png` | `fc469e56b50d8bf3` |
| `screenshots/01_Webots_Environment/20261207T191957Z_dashboard_executing.png` | Dashboard during go_to_room room=kitchen: arguments, elapsed time, measured progress (2.5 m left), motions. | live screenshot | `results_experiments/dashboard_20261207T191957Z/monitor_command.png` | `fa084301d9190550` |
| `screenshots/01_Webots_Environment/20261207T191957Z_dashboard_completed.png` | Dashboard after the command: COMPLETED with the tool's own message (reached the kitchen after 36 motions) and duration. | live screenshot | `results_experiments/dashboard_20261207T191957Z/monitor_success.png` | `9fb51e660e9931d7` |
| `screenshots/01_Webots_Environment/20261207T191957Z_dashboard_rejected.png` | Dashboard after go_to_object name=piano: REJECTED with the tool's own validation message and the matching regression test line. | live screenshot | `results_experiments/dashboard_20261207T191957Z/monitor_failure.png` | `1983288a7302b90e` |
| `screenshots/01_Webots_Environment/20261207T191957Z_dashboard_link_fault.png` | Genuine fault: the MCP session was stopped without closing; after more than 5 s without state updates (the screen shows the measured age) the dock shows DOCK SERVICE NOT RESPONDING with the measured age and what to do. | live screenshot | `results_experiments/dashboard_20261207T191957Z/monitor_link_fault.png` | `7bdfd6df2a4de120` |
| `screenshots/01_Webots_Environment/20261207T191957Z_dashboard_session_closed.png` | After a normal shutdown of the dock service: SESSION CLOSED (not a fault) with the last battery reading and test run. | live screenshot | `results_experiments/dashboard_20261207T191957Z/monitor_closed.png` | `cb29e6b5d5a00967` |
| `screenshots/01_Webots_Environment/20261207T191816Z_dashboard_selftest_overview_fixture.png` | Controller self-test screen at 512 x 320 (charging overview). Values are built-in test fixtures, NOT live state; shows layout and text fitting only. | controller self-test (fixture values) | `results_experiments/dashboard_selftest_512_20261207/station_04.png` | `e073f325267f70c5` |
| `screenshots/01_Webots_Environment/20261207T191911Z_dashboard_selftest_fault_fixture.png` | Controller self-test screen at 512 x 320 (robot fallen fault). Values are built-in test fixtures, NOT live state. | controller self-test (fixture values) | `results_experiments/dashboard_selftest_512_20261207/station_15.png` | `786d057622779c9b` |
| `evidence/07_dock_leds_and_monitor/dashboard_6dec_enlarged_monitor_summary.json` | Historical: the same 15/15 test on 6 Dec on the enlarged 0.64 x 0.40 m monitor of #74, which #75 reverted. | live log (superseded configuration) | `results_experiments/dashboard_20261206T081028Z/summary.json` | `023eed4eb0179eb7` |
| `evidence/07_dock_leds_and_monitor/dock_idle_live_summary.json` | Live dock recheck after the cleanup: lights animating, charging to full, 0 tool errors (#54, #55). | live log | `results_experiments/dock_idle_20261206T004438Z/summary.json` | `0a309455479ab424` |

## Mcp tools and logs

| File | Shows | Evidence | Source | sha256 |
|---|---|---|---|---|
| `evidence/10_mcp_tools_and_logs/allcmds_sweep_results.json` | Last single-run live sweep of all MCP commands, 5 Dec 2026 (summary + every call). | live log | `results_live/allcmds_20261205T162126Z/results.json` | `7dd0966bc96434d4` |
| `evidence/10_mcp_tools_and_logs/allcmds_sweep_trace.jsonl` | Per-call trace of the same 5 Dec sweep. | live log | `results_live/allcmds_20261205T162126Z/trace.jsonl` | `5d3c97026c6b6cff` |
| `evidence/10_mcp_tools_and_logs/allcmds_6dec_part1_trace.jsonl` | 6 Dec sweep, part 1: every call up to and including tour_house (88 calls); the run stopped before clean_house and wrote no results.json. | live log | `results_live/allcmds_20261206T035752Z/trace.jsonl` | `69c8ea4447f04341` |
| `evidence/10_mcp_tools_and_logs/allcmds_6dec_part2_resume_trace.jsonl` | Part 2, 7 Dec 2026: the same sweep resumed from clean_house (all_commands_live.py --from-clean-house, project venv) through the remaining sections. | live log | `results_live/allcmds_resume_20261207T192526Z/trace.jsonl` | `6e08f62999626b7c` |
| `evidence/10_mcp_tools_and_logs/allcmds_6dec_part2_resume_results.json` | Results of part 2 (summary + every call). | live log | `results_live/allcmds_resume_20261207T192526Z/results.json` | `11977078c6ca3c82` |
| `evidence/10_mcp_tools_and_logs/allcmds_6dec_merged_coverage.json` | Coverage over parts 1 and 2 together; each row keeps the run it came from. | live log | `results_live/allcmds_resume_20261207T192526Z/merged_coverage.json` | `48d8803336e13f0f` |
| `evidence/10_mcp_tools_and_logs/allcmds_6dec_part2_SWEEP_REPORT.md` | Per-command report of part 2 (tools/live/sweep_report.py). | live log | `results_live/allcmds_resume_20261207T192526Z/SWEEP_REPORT.md` | `05de3c6761f4f149` |
| `evidence/10_mcp_tools_and_logs/allcmds_6dec_part2_RUN_NOTE.md` | Totals over both parts (103/103 called, 101 with a successful valid call, 104/107 valid calls, 25/25 invalid inputs handled, 6/7 state checks) and the corrected 'red box home again' check. | live log (note written after the run) | `results_live/allcmds_resume_20261207T192526Z/RUN_NOTE.md` | `6d4b8eb641cf5059` |
| `evidence/10_mcp_tools_and_logs/allcmds_7dec_wrong_interpreter_RUN_NOTE.md` | Not cited: an earlier part-2 run on the system interpreter without the vision packages (choose_box_colour and the transfer failed for that reason); kept and explained here. | live log (note written after the run) | `results_live/allcmds_resume_20261207T170551Z/RUN_NOTE.md` | `c42b9849b055deb1` |
| `screenshots/06_Benchmark_Results/20261205T015939Z_mcp_sweep_history.png` | Commands with a successful valid call in successive sweeps. | plot of live data | `results/graphs/performance/mcp_sweep_history.png` | `0dbbae57a5ff01f1` |
| `evidence/10_mcp_tools_and_logs/unit_tests_junit.xml` | JUnit report of the offline test suite. | offline tests | `results_experiments/unit_tests_20261205/junit_final.xml` | `ccde0dd2f01de56d` |

## Capabilities without visual evidence

- **Voice input (Whisper speech-to-text)**: implemented and unit-tested (tests/nao/test_voice_chat.py); never run live with audio in this project: NOT VERIFIED live
- **Getting up from lying on the back**: NOT achieved; diagnosis in 08_motion_and_routines/getup_from_back_diagnosis.json and fix log #20
- **YOLO object detection**: optional, not used in any experiment: NOT VERIFIED
- **ROS 2 at run time**: not implemented
- **Detour around an obstacle or no-go zone that leaves a way through**: both kitchen trials were rejected (no safe path); not demonstrated

## Earlier copies kept after their source changed

Not current evidence; kept so no earlier copy is lost. The file name ends with the copy's sha256 prefix.

- `screenshots/06_Benchmark_Results/_superseded/20261205T121917Z_coverage_four_rooms_live_4cb2e5ea2ffc00b3.png`
