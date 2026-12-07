# Run note (written 2026-12-07 after the run; the run's own files are unchanged)

Part 2 of the 6 Dec sweep (`allcmds_20261206T035752Z` stopped after tour_house), resumed from clean_house with the
project interpreter `.venv\Scripts\python.exe` (Pillow, OpenCV and Ultralytics present). It replaces, as the cited
part 2, the earlier resume `allcmds_resume_20261207T170551Z`, which ran on the system interpreter without the vision
packages (see its RUN_NOTE.md); that folder is kept unchanged.

Corrected verify check: the row `object_locations` / verify "red box home again" was recorded as passed because the
script only checked that the tool answered. The tool's own reply in that row measures the red box on table 3 (upright,
not held), not on its home table 1, because `return_chocolate_box` had failed ("opposing finger contacts with the
chocolate box were not detected"). This check therefore FAILED. `tools/live/all_commands_live.py` now verifies the
measured table (`_red_box_home`); this run's files keep what was recorded.

Counts (both parts; computed from trace.jsonl of part 1 and results.json of part 2):
- commands: 103 of 103 called; 101 with at least one successful valid call (none: return_chocolate_box,
  recover_missing_boxes)
- valid calls: 104 of 107 succeeded (failed: return_chocolate_box, recover_missing_boxes after it, stand_up from
  lying on the back = known limitation, fix log #20)
- invalid inputs: 25 of 25 handled (rejected, refused, error or admissible false)
- state checks: 6 of 7 passed after the correction above (failed: red box home again)
- transfer_chocolate_box red 1 -> 3: ok, placement error 0.3 mm
console.log is a copy of results_live/resume2_console_20261207.log.
