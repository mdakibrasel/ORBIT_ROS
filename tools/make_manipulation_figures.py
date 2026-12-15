"""Copy the live stage screenshots used by the thesis manipulation figures into docs/report/figures, byte for byte.

    python tools/make_manipulation_figures.py

Sources (unedited Webots Supervisor exports written by the experiment runner at each stage of a live call):
  results_experiments/matrix_before_grasp_fix_20261205T060708Z/screenshots   transfer matrix 4, 5 Dec 2026 (8 of 8 ok)
  results_experiments/evidence_capture_20261205T163913Z                       colour selection at table 1, 5 Dec 2026
  results_experiments/retest_20261204T132626Z/screenshots                     clean_house quick sweep (T006, ok), 4 Dec 2026
  results_experiments/camera_after_20261205T063352Z/screenshots               clean stroke with the brush plate, 5 Dec 2026
  graphs/runs/20261208T061216Z_yolo_view_live_404/camera                      YOLO frame, 8 Dec 2026 (annotated by auto_evidence)
Writes docs/report/figures/manipulation_figures.sources.json (source path, sha256, stage metadata note).
A copy is refused if the destination already exists with different bytes.
"""
import glob, hashlib, json, os, shutil, sys
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
FIG = os.path.join(ROOT, "docs", "report", "figures")
M4 = os.path.join("results_experiments", "matrix_before_grasp_fix_20261205T060708Z", "screenshots")
EC = os.path.join("results_experiments", "evidence_capture_20261205T163913Z")
RT = os.path.join("results_experiments", "retest_20261204T132626Z", "screenshots")       # clean_house quick, 4 Dec
CA = os.path.join("results_experiments", "camera_after_20261205T063352Z", "screenshots")  # clean stroke, 5 Dec
YV = os.path.join("graphs", "runs", "20261208T061216Z_yolo_view_live_404", "camera")   # boxes drawn from the same frame's detections

WANT = {   # figure file: (folder, glob pattern)
    "manip_red_0_before.png": (M4, "*T001_*_000_before_*.png"),
    "manip_red_1_at_source.png": (M4, "*T001_*_001_at_source_table_*.png"),
    "manip_red_2_lifted.png": (M4, "*T001_*_002_grasp_lifted_*.png"),
    "manip_red_3_carry.png": (M4, "*T001_*_003_entered_room_*.png"),
    "manip_red_4_at_destination.png": (M4, "*T001_*_004_at_destination_table_*.png"),
    "manip_red_5_placed.png": (M4, "*T001_*_005_after_ok_*.png"),
    "manip_blue_lifted.png": (M4, "*T003_transfer_*_grasp_lifted_*.png"),
    "manip_blue_placed.png": (M4, "*T003_transfer_*_after_ok_*.png"),
    "manip_orange_lifted.png": (M4, "*T005_transfer_*_grasp_lifted_*.png"),
    "manip_orange_placed.png": (M4, "*T005_transfer_*_after_ok_*.png"),
    "manip_green_lifted.png": (M4, "*T007_transfer_*_grasp_lifted_*.png"),
    "manip_green_placed.png": (M4, "*T007_transfer_*_after_ok_*.png"),
    "perc_colour_robot_at_table1.png": (EC, "table1_robot_at_table.png"),
    "perc_colour_top_camera_table1.png": (EC, "table1_nao_top_camera.png"),
    "perc_yolo_living_room_annotated.png": (YV, "20261208T062532568Z_detect_annotated.png"),
    "clean_1_kitchen.png": (RT, "*T006_clean_house_021_entered_room_*.png"),
    "clean_2_living_room.png": (RT, "*T006_clean_house_022_entered_room_*.png"),
    "clean_3_bedroom.png": (RT, "*T006_clean_house_023_entered_room_*.png"),
    "clean_4_bathroom.png": (RT, "*T006_clean_house_026_entered_room_*.png"),
    "clean_5_done.png": (RT, "*T006_clean_house_027_after_ok_*.png"),
    "clean_6_stroke_brush_plate.png": (CA, "camera_after_clean_stroke_01_t2s.png"),
    "safety_obstacle_overhead_before.png": (EC, "unmapped_obstacle_overhead_before.png"),
    # safety_obstacle_path.png and safety_no_go_zone_path.png: redrawn with larger text from the same run's logged
    # trajectories by tools/make_safety_maps.py (checked pixel-identical to the run's images at the original settings)
}


def sha(p):
    with open(p, "rb") as f: return hashlib.sha256(f.read()).hexdigest()


def main():
    meta = {}
    for name, (folder, pat) in WANT.items():
        hits = sorted(glob.glob(os.path.join(ROOT, folder, pat)))
        if len(hits) != 1: raise SystemExit(f"{name}: expected one source for {pat}, found {len(hits)}")
        src, dst = hits[0], os.path.join(FIG, name)
        if os.path.exists(dst) and sha(dst) != sha(src): raise SystemExit(f"{name}: exists with different bytes; not overwritten")
        shutil.copyfile(src, dst)
        side = os.path.splitext(src)[0] + ".json"
        note = None
        if os.path.exists(side):
            d = json.load(open(side, encoding="utf-8"))
            note = {k: d.get(k) for k in ("task_id", "stage", "timestamp_utc", "simulation_time_s", "robot_pose", "note")}
        meta[name] = {"source": os.path.relpath(src, ROOT).replace("\\", "/"), "sha256": sha(dst), "stage": note}
        print(name, "<-", meta[name]["source"])
    with open(os.path.join(FIG, "manipulation_figures.sources.json"), "w", encoding="utf-8") as f: json.dump(meta, f, indent=1)


if __name__ == "__main__":
    sys.exit(main())
