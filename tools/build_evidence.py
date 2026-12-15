"""Assemble the curated evidence: copies (never moves) of genuine experiment outputs under meaningful names, plus
evidence/EVIDENCE_INDEX.md. Images go to the central screenshot folder (screenshots/<category>/, the one place for all
project images), named <run UTC time>_<name> so each folder lists them in the order they were made; logs, JSON and other
records go to evidence/<category>/.

Every entry names its source file; the copy is byte-identical. Sources are Webots Supervisor exports, the NAO's own camera
frames, plots drawn from logged measurements, and the logs themselves. Nothing here is generated or edited.
Capabilities without supporting files are listed as such at the end of the index.

    python tools/build_evidence.py
"""
import glob, hashlib, os, re, shutil, sys, time
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(ROOT, "evidence")
SHOTS = os.path.join(ROOT, "screenshots")
IMAGE_EXT = (".png", ".gif", ".jpg", ".jpeg")
CENTRAL = {"01_environment_and_dock": "01_Webots_Environment", "02_walking_and_navigation": "03_Robot_Execution",
           "03_obstacles_and_safety": "05_Safety_and_Recovery", "04_grasp_and_transfer": "04_Task_Execution",
           "05_cleaning_and_coverage": "04_Task_Execution", "06_camera_and_perception": "03_Robot_Execution",
           "07_dock_leds_and_monitor": "01_Webots_Environment", "08_motion_and_routines": "03_Robot_Execution",
           "09_language_and_llm": "02_System_Architecture", "10_mcp_tools_and_logs": "02_System_Architecture"}
PLOT_CATEGORY = "06_Benchmark_Results"         # plots drawn from logged measurements
R, L = "results_experiments", "results_live"

# (category, new name, source glob relative to ROOT (newest match is used), what it shows, evidence level)
E = [
    # 01 environment and docking
    ("01_environment_and_dock", "house_exterior_west_facade.png", f"{R}/house_views_door_window_station_*/exterior_west_facade.png",
     "The simulated house from outside: west facade with the main entrance and the kitchen window (Webots export).", "live screenshot"),
    ("01_environment_and_dock", "house_living_room_from_entrance.png", f"{R}/house_views_door_window_station_*/interior_entrance_from_living_room.png",
     "Living room seen from inside near the entrance.", "live screenshot"),
    ("01_environment_and_dock", "nao_docked_start_overview.png", f"{R}/dock_start_verify_*/dock_overview.png",
     "NAO at its world start pose, standing on the charging dock (no teleport; start pose from the world file).", "live screenshot"),
    ("01_environment_and_dock", "nao_docked_feet_on_slab_side.png", f"{R}/dock_start_verify_*/feet_side.png",
     "Side view of the docked feet: soles rest on the 3.6 mm deck slab without clipping.", "live screenshot"),
    ("01_environment_and_dock", "nao_docked_start_current_build.png", f"{R}/evidence_capture_20261205T163913Z/dock_start_wide.png",
     "Docked start on the final build (evidence capture run of 5 Dec 2026).", "live screenshot"),
    ("01_environment_and_dock", "nao_docked_start_side_view.png", f"{R}/evidence_capture_20261205T164411Z/dock_start_side.png",
     "Docked start, side view (final build).", "live screenshot"),
    # 02 walking and navigation
    ("02_walking_and_navigation", "planned_vs_travelled_paths.png", "results/graphs/navigation/planned_vs_travelled.png",
     "Planned A* route against the Supervisor-measured path for live go_to_room walks (plot of logged poses).", "plot of live data"),
    ("02_walking_and_navigation", "go_to_room_kitchen_path_map.png", "docs/report/figures/nav_kitchen_map.png",
     "Report Figure 4.1: live walk living room -> kitchen, planned 3.21 m vs walked 3.04 m, 34 motions.", "plot of live data"),
    ("02_walking_and_navigation", "navigate_kitchen_camera_t08s.png", f"{R}/camera_after_20261205T063352Z/screenshots/camera_after_navigate_kitchen_02_t8s.png",
     "NAO walking to the kitchen, 8 s into the walk (display camera after the viewpoint fix).", "live screenshot"),
    ("02_walking_and_navigation", "navigate_kitchen_camera_end.png", f"{R}/camera_after_20261205T063352Z/screenshots/camera_after_navigate_kitchen_end.png",
     "End of the same walk: robot in the kitchen.", "live screenshot"),
    ("02_walking_and_navigation", "tour_house_entered_room.png", f"{R}/retest_20261204T132626Z/screenshots/*T005_tour_house_015_entered_room_*.png",
     "tour_house: robot entering a room during the house tour (sweep retest 4 Dec 2026).", "live screenshot"),
    # 03 obstacles and safety
    ("03_obstacles_and_safety", "unmapped_obstacle_path.png", f"{R}/evidence_capture_20261205T163913Z/unmapped_obstacle_path.png",
     "Unmapped 0.3 m box placed in the living-room/kitchen doorway (the only way in): the floor camera saw it at 0.69 m, the robot stopped 0.85 m from it without touching it and reported no safe path (status rejected).", "plot of live data"),
    ("03_obstacles_and_safety", "unmapped_obstacle_detour_path.png", f"{R}/evidence_capture_20261205T164411Z/unmapped_obstacle_detour_path.png",
     "Unmapped 0.3 m box placed 2.2 m along the route, just inside the kitchen: the camera saw it at (4.94, 5.17), the robot stopped 1.27 m from it (box moved 0.0 m) and reported no safe path (rejected). It did not plan a detour, although free floor exists on both sides: the planner's clearance around an unmapped sighting is conservative. Detour behaviour is therefore NOT demonstrated.", "plot of live data"),
    ("03_obstacles_and_safety", "unmapped_obstacle_detour_overhead_after.png", f"{R}/evidence_capture_20261205T164411Z/unmapped_obstacle_detour_overhead_after.png",
     "Overhead view after the kitchen-obstacle walk.", "live screenshot"),
    ("03_obstacles_and_safety", "no_go_zone_detour_path.png", f"{R}/evidence_capture_20261205T164411Z/no_go_zone_detour_path.png",
     "0.3 m no-go zone 2.2 m along the route, inside the kitchen: rejected with no safe path, 0 motions (minimum distance to the zone centre 1.96 m). No detour demonstrated.", "plot of live data"),
    ("03_obstacles_and_safety", "evidence_capture_detour_summary.json", f"{R}/evidence_capture_20261205T164411Z/summary.json",
     "Results of the two kitchen scenarios (tool replies, minimum distances).", "live log"),
    ("03_obstacles_and_safety", "unmapped_obstacle_overhead_before.png", f"{R}/evidence_capture_20261205T163913Z/unmapped_obstacle_overhead_before.png",
     "Overhead view before the walk: robot on the dock, orange box on the route.", "live screenshot"),
    ("03_obstacles_and_safety", "unmapped_obstacle_overhead_after.png", f"{R}/evidence_capture_20261205T163913Z/unmapped_obstacle_overhead_after.png",
     "Overhead view after the walk.", "live screenshot"),
    ("03_obstacles_and_safety", "no_go_zone_path.png", f"{R}/evidence_capture_20261205T163913Z/no_go_zone_path.png",
     "0.4 m no-go zone placed in the doorway (the only way in): the planner found no route avoiding it and the robot did not move (0 motions).", "plot of live data"),
    ("03_obstacles_and_safety", "no_go_zone_overhead_after.png", f"{R}/evidence_capture_20261205T163913Z/no_go_zone_overhead_after.png",
     "Overhead view after the no-go-zone walk.", "live screenshot"),
    ("03_obstacles_and_safety", "evidence_capture_summary.json", f"{R}/evidence_capture_20261205T163913Z/summary.json",
     "Results of the evidence capture run: tool replies, path samples, distances, stop-latch and argument-validation replies.", "live log"),
    ("03_obstacles_and_safety", "brush_collision_before_fix.png", f"{R}/brush_before_room_*/screenshots/brush_before_clean_living_room_end.png",
     "Before fix #23: end of a living-room clean with the old brush attachment.", "live screenshot (before fix)"),
    ("03_obstacles_and_safety", "brush_collision_after_fix_house.png", f"{R}/brush_after_house_*/screenshots/*.png",
     "After fix #23: full-house quick clean with the brush placed every step (0 jumps, 0 overlaps in summary.json).", "live screenshot"),
    # 04 grasping and transfers
    ("04_grasp_and_transfer", "transfer_red_1to3_a_before.png", f"{R}/matrix_before_grasp_fix_20261205T060708Z/screenshots/*T001*_000_before_*.png",
     "Matrix 4, red box table 1 -> 3: before the task.", "live screenshot"),
    ("04_grasp_and_transfer", "transfer_red_1to3_b_at_source_table.png", f"{R}/matrix_before_grasp_fix_20261205T060708Z/screenshots/*T001*_001_at_source_table_*.png",
     "Robot settled in front of table 1.", "live screenshot"),
    ("04_grasp_and_transfer", "transfer_red_1to3_c_grasp_lifted.png", f"{R}/matrix_before_grasp_fix_20261205T060708Z/screenshots/*T001*_002_grasp_lifted_*.png",
     "Box pinched between the fingers and lifted.", "live screenshot"),
    ("04_grasp_and_transfer", "transfer_red_1to3_d_at_destination.png", f"{R}/matrix_before_grasp_fix_20261205T060708Z/screenshots/*T001*_004_at_destination_table_*.png",
     "Robot at table 3 carrying the box.", "live screenshot"),
    ("04_grasp_and_transfer", "transfer_red_1to3_e_placed.png", f"{R}/matrix_before_grasp_fix_20261205T060708Z/screenshots/*T001*_005_after_ok_*.png",
     "Box placed on table 3 (placement error 0.1 mm in matrix_results.log).", "live screenshot"),
    ("04_grasp_and_transfer", "transfer_green_3to4_placed.png", f"{R}/matrix_before_grasp_fix_20261205T060708Z/screenshots/*T007*_048_after_ok_*.png",
     "Green box placed on table 4 (0.1 mm).", "live screenshot"),
    ("04_grasp_and_transfer", "matrix4_results.log", f"{R}/matrix_before_grasp_fix_20261205T060708Z/matrix_results.log",
     "Log of all 8 transfers and returns after the fixes (8/8 ok, 0.1-7.5 mm).", "live log"),
    ("04_grasp_and_transfer", "settle_retry_check_results.log", f"{R}/matrix_settle_retry_20261205/matrix_results.log",
     "Live check after fix #49 (6 entries): red 1->3 ok twice (0.1, 2.9 mm), red return ok once; one return failed (camera did not confirm the box, #50), one transfer stopped on a turn that did not rotate (#51); the settle retry was not triggered.", "live log"),
    ("04_grasp_and_transfer", "matrix3_outcomes_before_fixes.png", "results/graphs/manipulation/transfer_matrix3_outcomes.png",
     "Matrix 3 (before the fixes): outcome by failure group.", "plot of live data (before fix)"),
    ("04_grasp_and_transfer", "colour_detection_robot_at_table1.png", f"{R}/evidence_capture_20261205T163913Z/table1_robot_at_table.png",
     "Robot in front of table 1 for the colour selection.", "live screenshot"),
    ("04_grasp_and_transfer", "colour_detection_table1_camera.png", f"{R}/evidence_capture_20261205T163913Z/table1_nao_top_camera.png",
     "NAO top-camera frame at table 1: six coloured boxes; choose_box_colour selected the red one by colour segmentation (bbox in summary.json). The optional YOLO detector found 0 objects in this frame.", "live camera frame"),
    # 05 cleaning
    ("05_cleaning_and_coverage", "coverage_four_rooms_live.png", "docs/report/figures/coverage_rooms.png",
     "Report Figure 7.2: live coverage maps of the four rooms (95.5-97.9 %).", "plot of live data"),
    ("05_cleaning_and_coverage", "coverage_whole_house_live.png", f"{R}/coverage_after_live_webots_20261205T095640Z/house_map.png",
     "Live whole-house clean in one clean_house call: 95.6 % (1142/1195 cells), 291 min.", "plot of live data"),
    ("05_cleaning_and_coverage", "coverage_whole_house_live_results.json", f"{R}/coverage_after_live_webots_20261205T095640Z/results.json",
     "Results of the live bedroom, bathroom and whole-house runs.", "live log"),
    ("05_cleaning_and_coverage", "coverage_kinematic_before.png", f"{R}/coverage_before_fake_20261205T043904Z/house_map.png",
     "Kinematic model, full pattern, before the coverage changes (94.1 % house).", "offline (kinematic model)"),
    ("05_cleaning_and_coverage", "coverage_kinematic_after.png", f"{R}/coverage_after5_fake_20261205T045633Z/house_map.png",
     "Kinematic model, full pattern, after the coverage changes (96.1 % house).", "offline (kinematic model)"),
    ("05_cleaning_and_coverage", "clean_stroke_camera.png", f"{R}/camera_after_20261205T063352Z/screenshots/camera_after_clean_stroke_end.png",
     "A cleaning stroke with the brush plate under the robot.", "live screenshot"),
    # 06 camera and perception
    ("06_camera_and_perception", "nao_top_camera_from_dock.png", f"{R}/evidence_capture_20261205T163913Z/dock_start_nao_top_camera.png",
     "The NAO's own top camera frame from the dock (raw Webots camera image).", "live camera frame"),
    ("06_camera_and_perception", "display_camera_table_approach_t16s.png", f"{R}/camera_after_20261205T063352Z/screenshots/camera_after_approach_table_1_03_t16s.png",
     "Display camera tracking the robot during a table approach (after fix #43: robot in view in 100 % of samples).", "live screenshot"),
    ("06_camera_and_perception", "display_camera_before_fix_t16s.png", f"{R}/camera_after_20261205T060642Z/screenshots/camera_after_approach_table_1_03_t16s.png",
     "Same moment before fix #43, for comparison.", "live screenshot (before fix)"),
    ("06_camera_and_perception", "lighting_walls_before_after.png", "results/graphs/perception/walls_before_after.png",
     "Wall lighting metrics before and after fix #28 (from 16 wall-facing live views).", "plot of live data"),
    # 07 dock, LEDs, monitor
    ("07_dock_leds_and_monitor", "dock_state_charging.png", f"{R}/dock_rgb_20261205T055337Z/charging_a_front.png", "Dock lighting: charging (cyan/blue/purple flow).", "live screenshot"),
    ("07_dock_leds_and_monitor", "dock_state_full.png", f"{R}/dock_rgb_20261205T055337Z/full_a_front.png", "Dock lighting: full (steady green).", "live screenshot"),
    ("07_dock_leds_and_monitor", "dock_state_task_received.png", f"{R}/dock_rgb_20261205T055337Z/task_received_a_front.png", "Dock lighting: task received.", "live screenshot"),
    ("07_dock_leds_and_monitor", "dock_state_standby.png", f"{R}/dock_rgb_20261205T055337Z/standby_a_front.png", "Dock lighting: standby.", "live screenshot"),
    ("07_dock_leds_and_monitor", "dock_state_error.png", f"{R}/dock_rgb_20261205T055337Z/error_a_front.png", "Dock lighting: error (red pulse).", "live screenshot"),
    ("07_dock_leds_and_monitor", "station_monitor_charging.png", f"{R}/station_cycle_20261205T054352Z/01_charging_monitor.png", "Wall monitor while charging at the start of the station cycle.", "live screenshot"),
    ("07_dock_leds_and_monitor", "station_monitor_task_done.png", f"{R}/station_cycle_20261205T054352Z/02_task_done_monitor.png", "Monitor after the kitchen task.", "live screenshot"),
    ("07_dock_leds_and_monitor", "station_monitor_charging_again.png", f"{R}/station_cycle_20261205T054352Z/03_charging_again_monitor.png", "Monitor after the automatic return: charging again.", "live screenshot"),
    ("07_dock_leds_and_monitor", "station_cycle_summary.json", f"{R}/station_cycle_20261205T054352Z/summary.json", "Station cycle result (returned_and_charging: true).", "live log"),
    ("07_dock_leds_and_monitor", "dock_workflow_timeline.png", "results/graphs/performance/dock_workflow_timeline.png", "Battery and dock state over a live dock workflow.", "plot of live data"),
    ("07_dock_leds_and_monitor", "dock_anim_charging.gif", f"{R}/dock_led_anim_20261205T221457Z/film_charging.gif", "Animated dock lights, charging: gradient, radial wave, inner comets (frames 0.06 s apart).", "live frame sequence"),
    ("07_dock_leds_and_monitor", "dock_anim_full.gif", f"{R}/dock_led_anim_20261205T221457Z/film_full.gif", "Charging -> full: completion pulse, then steady green.", "live frame sequence"),
    ("07_dock_leds_and_monitor", "dock_anim_error.gif", f"{R}/dock_led_anim_20261205T221457Z/film_error.gif", "Error: soft red pulse.", "live frame sequence"),
    ("07_dock_leds_and_monitor", "dock_anim_standby.gif", f"{R}/dock_led_anim_20261205T221457Z/film_standby.gif", "Idle/standby: dim blue, slow glide.", "live frame sequence"),
    ("07_dock_leds_and_monitor", "dock_anim_real_left.png", f"{R}/dock_led_anim_20261205T221457Z/real_left_high.png", "Robot moved off the dock: real state undocked, lights back to idle blue.", "live screenshot"),
    ("07_dock_leds_and_monitor", "dock_anim_after_reset.png", f"{R}/dock_led_anim_20261205T221457Z/after_reset_front.png", "Dock lights after a simulation reset.", "live screenshot"),
    ("07_dock_leds_and_monitor", "dock_anim_summary.json", f"{R}/dock_led_anim_20261205T221457Z/summary.json", "Measured LED animation: states, transitions, per-step change, real dock, reset.", "live log"),
    # 08 motion and routines
    ("08_motion_and_routines", "dance_after.png", f"{R}/videotest_20261205T015308Z/screenshots/*T001_dance_001_after_ok_*.png", "After the dance routine (status ok, upright).", "live screenshot"),
    ("08_motion_and_routines", "tai_chi_support_margin.png", "results/graphs/motion/taichi_support_margin.png", "Centre of mass vs support polygon during tai chi (logged live).", "plot of live data"),
    ("08_motion_and_routines", "sit_down_after.png", f"{R}/allcmds_20261204T121207Z/screenshots/*T024_sit_down_050_after_ok_*.png", "Robot in the sitting (crouch) posture.", "live screenshot"),
    ("08_motion_and_routines", "lie_down_after.png", f"{R}/allcmds_20261204T121207Z/screenshots/*T033_lie_down_079_after_ok_*.png", "Robot lying on its back after lie_down.", "live screenshot"),
    ("08_motion_and_routines", "getup_from_back_search_trials.jsonl", f"{R}/getup_back_search_*/trials.jsonl", "Live search for a get-up-from-back motion (fix log #20): 8 roll/sit-up candidates, all ended on the back.", "live log"),
    ("08_motion_and_routines", "getup_from_back_diagnosis.json", f"{R}/getup_back_search_*/diagnosis.json", "Per-keyframe torso orientation, joint tracking and torque saturation for 3 get-up candidates: joints reach their targets, torso stays flat (root cause of fix log #20).", "live log"),
    # 09 language
    ("09_language_and_llm", "cost_trials.jsonl", f"{R}/cost_20261205/trials.jsonl", "36 stepwise/auto trials with tokens, latency, success, answers (incl. Bengali T6).", "live log"),
    ("09_language_and_llm", "cost_trials_meta.json", f"{R}/cost_20261205/meta.json", "Model, provider and task list of the cost run.", "live log"),
    ("09_language_and_llm", "cost_completion_trials.jsonl", f"{R}/cost_20261205_completion/trials.jsonl", "Rerun of the trials that hit the Groq quota.", "live log"),
    ("09_language_and_llm", "cost_completion_retry1_trials.jsonl", f"{R}/cost_20261205_completion_retry1/trials.jsonl", "Retry 1 of the quota-refused trials (2 valid, 5 refused again, all kept).", "live log"),
    ("09_language_and_llm", "cost_completion_retry2_trials.jsonl", f"{R}/cost_20261205_completion_retry2/trials.jsonl", "Retry 2 with three API keys and failover: the last 5 trials, all valid (key per trial recorded).", "live log"),
    ("09_language_and_llm", "cost_ATTEMPTS.md", f"{R}/cost_20261205_completion/ATTEMPTS.md", "Every completion attempt, its outcome and validation; source of the report's cost table (tools/cost_table.py).", "live log"),
    ("09_language_and_llm", "terminal_monitor_live_failover.txt", f"{L}/monitor_live_20261206T040248Z.txt", "Live orbit_chat terminal output: provider, model, port, per-key quota, key failover groq#1 -> #2 -> #3, tool progress, run summaries llm_calls=2, key_switches=2 (fix log #64, which names the file ...040249Z, one second later than the file on disk).", "live log"),
    # 06b display camera, zoom, free camera (6 Dec)
    ("06_camera_and_perception", "camera_free_live_summary.json", f"{R}/camera_free_20261206T033600Z/summary.json", "Live: tracking framing (1952/1952 samples left of the overlays), free mode (ORBIT moved the view 0.0 m), real mouse messages, follow again (fix log #61, #62).", "live log"),
    ("06_camera_and_perception", "camera_tracking_kitchen.png", "screenshots/03_Robot_Execution/20261206T033855409200Z_cam_track_kitchen_snapshot.png", "Display camera tracking the robot in the kitchen after the framing fix (#61).", "live screenshot"),
    ("06_camera_and_perception", "camera_free_after_mouse.png", "screenshots/03_Robot_Execution/20261206T034150663000Z_cam_free_after_mouse_snapshot.png", "Free camera after the test's posted mouse drags and wheel: Webots' own mouse handling moved the view (here close into a plant); ORBIT did not move it back (#62).", "live screenshot"),
    ("06_camera_and_perception", "zoom_live_summary.json", f"{R}/zoom_20261206T014245Z/summary.json", "Live zoom checks: centre and cursor-centred zoom in/out, limits, user view respected (19/19, fix log #56-58).", "live log"),
    ("06_camera_and_perception", "zoom_cursor_done.png", "screenshots/03_Robot_Execution/20261206T014326799100Z_zoom_cursor_done_snapshot.png", "View after the cursor-centred zooms.", "live screenshot"),
    ("07_dock_leds_and_monitor", "dashboard_live_summary.json", f"{R}/dashboard_20261207T191957Z/summary.json", "Live dock dashboard test on the original 0.40 x 0.25 m, 512 x 320 monitor (tools/live/dashboard_live.py, fix log #74, #75): customData received by the station in each state and 15/15 checks.", "live log"),
    ("07_dock_leds_and_monitor", "dashboard_charging.png", f"{R}/dashboard_20261207T191957Z/monitor_charging.png", "Dashboard while docked and charging: battery, ETA, system status, regression result, MCP tool list.", "live screenshot"),
    ("07_dock_leds_and_monitor", "dashboard_executing.png", f"{R}/dashboard_20261207T191957Z/monitor_command.png", "Dashboard during go_to_room room=kitchen: arguments, elapsed time, measured progress (2.5 m left), motions.", "live screenshot"),
    ("07_dock_leds_and_monitor", "dashboard_completed.png", f"{R}/dashboard_20261207T191957Z/monitor_success.png", "Dashboard after the command: COMPLETED with the tool's own message (reached the kitchen after 36 motions) and duration.", "live screenshot"),
    ("07_dock_leds_and_monitor", "dashboard_rejected.png", f"{R}/dashboard_20261207T191957Z/monitor_failure.png", "Dashboard after go_to_object name=piano: REJECTED with the tool's own validation message and the matching regression test line.", "live screenshot"),
    ("07_dock_leds_and_monitor", "dashboard_link_fault.png", f"{R}/dashboard_20261207T191957Z/monitor_link_fault.png", "Genuine fault: the MCP session was stopped without closing; after more than 5 s without state updates (the screen shows the measured age) the dock shows DOCK SERVICE NOT RESPONDING with the measured age and what to do.", "live screenshot"),
    ("07_dock_leds_and_monitor", "dashboard_session_closed.png", f"{R}/dashboard_20261207T191957Z/monitor_closed.png", "After a normal shutdown of the dock service: SESSION CLOSED (not a fault) with the last battery reading and test run.", "live screenshot"),
    ("07_dock_leds_and_monitor", "dashboard_selftest_overview_fixture.png", f"{R}/dashboard_selftest_512_20261207/station_04.png", "Controller self-test screen at 512 x 320 (charging overview). Values are built-in test fixtures, NOT live state; shows layout and text fitting only.", "controller self-test (fixture values)"),
    ("07_dock_leds_and_monitor", "dashboard_selftest_fault_fixture.png", f"{R}/dashboard_selftest_512_20261207/station_15.png", "Controller self-test screen at 512 x 320 (robot fallen fault). Values are built-in test fixtures, NOT live state.", "controller self-test (fixture values)"),
    ("07_dock_leds_and_monitor", "dashboard_6dec_enlarged_monitor_summary.json", f"{R}/dashboard_20261206T081028Z/summary.json", "Historical: the same 15/15 test on 6 Dec on the enlarged 0.64 x 0.40 m monitor of #74, which #75 reverted.", "live log (superseded configuration)"),
    ("07_dock_leds_and_monitor", "dock_idle_live_summary.json", f"{R}/dock_idle_20261206T004438Z/summary.json", "Live dock recheck after the cleanup: lights animating, charging to full, 0 tool errors (#54, #55).", "live log"),
    # 10 MCP sweep and logs
    ("10_mcp_tools_and_logs", "allcmds_sweep_results.json", f"{L}/allcmds_20261205T162126Z/results.json", "Last single-run live sweep of all MCP commands, 5 Dec 2026 (summary + every call).", "live log"),
    ("10_mcp_tools_and_logs", "allcmds_sweep_trace.jsonl", f"{L}/allcmds_20261205T162126Z/trace.jsonl", "Per-call trace of the same 5 Dec sweep.", "live log"),
    ("10_mcp_tools_and_logs", "allcmds_6dec_part1_trace.jsonl", f"{L}/allcmds_20261206T035752Z/trace.jsonl", "6 Dec sweep, part 1: every call up to and including tour_house (88 calls); the run stopped before clean_house and wrote no results.json.", "live log"),
    ("10_mcp_tools_and_logs", "allcmds_6dec_part2_resume_trace.jsonl", f"{L}/allcmds_resume_20261207T192526Z/trace.jsonl", "Part 2, 7 Dec 2026: the same sweep resumed from clean_house (all_commands_live.py --from-clean-house, project venv) through the remaining sections.", "live log"),
    ("10_mcp_tools_and_logs", "allcmds_6dec_part2_resume_results.json", f"{L}/allcmds_resume_20261207T192526Z/results.json", "Results of part 2 (summary + every call).", "live log"),
    ("10_mcp_tools_and_logs", "allcmds_6dec_merged_coverage.json", f"{L}/allcmds_resume_20261207T192526Z/merged_coverage.json", "Coverage over parts 1 and 2 together; each row keeps the run it came from.", "live log"),
    ("10_mcp_tools_and_logs", "allcmds_6dec_part2_SWEEP_REPORT.md", f"{L}/allcmds_resume_20261207T192526Z/SWEEP_REPORT.md", "Per-command report of part 2 (tools/live/sweep_report.py).", "live log"),
    ("10_mcp_tools_and_logs", "allcmds_6dec_part2_RUN_NOTE.md", f"{L}/allcmds_resume_20261207T192526Z/RUN_NOTE.md", "Totals over both parts (103/103 called, 101 with a successful valid call, 104/107 valid calls, 25/25 invalid inputs handled, 6/7 state checks) and the corrected 'red box home again' check.", "live log (note written after the run)"),
    ("10_mcp_tools_and_logs", "allcmds_7dec_wrong_interpreter_RUN_NOTE.md", f"{L}/allcmds_resume_20261207T170551Z/RUN_NOTE.md", "Not cited: an earlier part-2 run on the system interpreter without the vision packages (choose_box_colour and the transfer failed for that reason); kept and explained here.", "live log (note written after the run)"),
    ("10_mcp_tools_and_logs", "mcp_sweep_history.png", "results/graphs/performance/mcp_sweep_history.png", "Commands with a successful valid call in successive sweeps.", "plot of live data"),
    ("10_mcp_tools_and_logs", "unit_tests_junit.xml", f"{R}/unit_tests_*/junit_final.xml", "JUnit report of the offline test suite.", "offline tests"),
]

NOT_COVERED = [
    ("Voice input (Whisper speech-to-text)", "implemented and unit-tested (tests/nao/test_voice_chat.py); never run live with audio in this project: NOT VERIFIED live"),
    ("Getting up from lying on the back", "NOT achieved; diagnosis in 08_motion_and_routines/getup_from_back_diagnosis.json and fix log #20"),
    ("YOLO object detection", "optional, not used in any experiment: NOT VERIFIED"),
    ("ROS 2 at run time", "not implemented"),
    ("Detour around an obstacle or no-go zone that leaves a way through", "both kitchen trials were rejected (no safe path); not demonstrated"),
]


def sha(p):
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for b in iter(lambda: f.read(1 << 20), b""): h.update(b)
    return h.hexdigest()[:16]


def rel(p):
    return os.path.relpath(p, ROOT).replace("\\", "/")


def run_stamp(src):
    """UTC time of the source's run: the last YYYYMMDDTHHMMSS in its path, else the file's modification time."""
    m = re.findall(r"(\d{8}T\d{6})", rel(src))
    return (m[-1] + "Z") if m else time.strftime("%Y%m%dT%H%M%SZ", time.gmtime(os.path.getmtime(src)))


def destination(cat, name, src, level):
    """Images: screenshots/<category>/<run stamp>_<name>; other files: evidence/<cat>/<name>."""
    if name.lower().endswith(IMAGE_EXT):
        folder = PLOT_CATEGORY if level.startswith("plot") else CENTRAL[cat]
        return os.path.join(SHOTS, folder, f"{run_stamp(src)}_{name}")
    return os.path.join(OUT, cat, name)


def main():
    rows, missing, superseded = [], [], []
    for cat, name, pattern, what, level in E:
        hits = sorted(glob.glob(os.path.join(ROOT, pattern)), key=os.path.getmtime)
        if not hits: missing.append((cat, name, pattern)); continue
        src = hits[-1]
        dst = destination(cat, name, src, level)
        os.makedirs(os.path.dirname(dst), exist_ok=True)
        if os.path.exists(dst) and sha(dst) != sha(src):
            # an earlier copy may be the only remaining copy of a regenerated file: keep it, never overwrite it
            stem, ext = os.path.splitext(os.path.basename(dst))
            old = os.path.join(os.path.dirname(dst), "_superseded", f"{stem}_{sha(dst)}{ext}")
            os.makedirs(os.path.dirname(old), exist_ok=True)
            if not os.path.exists(old): shutil.move(dst, old)
            else: os.remove(dst)
            superseded.append((rel(dst), rel(old)))
        if not os.path.exists(dst): shutil.copy2(src, dst)
        if sha(dst) != sha(src): raise SystemExit(f"copy differs from its source: {dst}")
        rows.append((cat, rel(dst), rel(src), what, level, sha(dst)))
    with open(os.path.join(OUT, "EVIDENCE_INDEX.md"), "w", encoding="utf-8") as f:
        f.write("# ORBIT ROS evidence index\n\nCopies of genuine experiment outputs (Webots Supervisor exports, NAO camera frames, "
                "plots of logged measurements, logs). Each copy is byte-identical to the source listed (sha256 prefix given). "
                "Built by `python tools/build_evidence.py`; the originals stay where they are. Images are kept in the central "
                "screenshot folder (`screenshots/<category>/`, named `<run UTC time>_<name>`); logs and other records are kept "
                "here in `evidence/`. Paths are relative to the project root.\n\n")
        cur = None
        for cat, path, src, what, level, h in rows:
            if cat != cur:
                f.write(f"\n## {cat.replace('_', ' ')[3:].capitalize()}\n\n| File | Shows | Evidence | Source | sha256 |\n|---|---|---|---|---|\n"); cur = cat
            f.write(f"| `{path}` | {what} | {level} | `{src}` | `{h}` |\n")
        f.write("\n## Capabilities without visual evidence\n\n")
        for cap, why in NOT_COVERED: f.write(f"- **{cap}**: {why}\n")
        if missing:
            f.write("\n## Expected files not found when the index was built\n\n")
            for cat, name, pattern in missing: f.write(f"- `{cat}/{name}` (pattern `{pattern}`)\n")
        kept = sorted(rel(os.path.join(dp, x)) for top in (OUT, SHOTS) for dp, _, fn in os.walk(top)
                      if "_superseded" in rel(dp).split("/") for x in fn)
        if kept:
            f.write("\n## Earlier copies kept after their source changed\n\nNot current evidence; kept so no earlier copy is lost. "
                    "The file name ends with the copy's sha256 prefix.\n\n")
            for p in kept: f.write(f"- `{p}`\n")
    print(f"{len(rows)} files in the index, {len(missing)} not found, {len(superseded)} earlier copies kept -> {OUT}")
    for cur, old in superseded: print("  kept earlier copy:", cur, "->", old)
    for m in missing: print("  missing:", m[2])


if __name__ == "__main__":
    main()
