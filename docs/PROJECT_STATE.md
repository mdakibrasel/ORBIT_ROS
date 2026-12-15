# ORBIT ROS: project state record

Last updated: 2026-12-08 (UTC). Central continuity record: give this file to a new session and update it at every
milestone. Status words: IMPLEMENTED AND VERIFIED, IMPLEMENTED BUT NOT VERIFIED, PARTIALLY IMPLEMENTED,
NOT IMPLEMENTED, KNOWN LIMITATION.

## 1. Identity

- System: **ORBIT ROS v1.00** (`VERSION` file, MCP server and chat banners). Thesis title (exact): "Application of Large
  Language Models to Control Robots in a Simulation Environment" (BME VIK template, English). Author: Md Akib Rasel.
- Robot: simulated NAO humanoid in a furnished house, Webots **R2027a** only (no physical robot). ROS 2 is not integrated or used at
  run time (no ROS 2 code in the repository; ROS 2 integration is future work).
- Project folder: `C:\Users\mdaki\Desktop\LLM_Robot_Project\ORBIT_ROS_v1.0.0_RUN` (earlier `ORBIT_ROS_v0.16.2_RUN`).
  Planned name `ORBIT_ROS_v1.00_RUN`: not yet renamed, see section 6.

## 2. Architecture (short)

AI client (Claude Desktop / VS Code / `orbit_chat.py` / `scripts/voice_chat.py`) -> MCP server `orbit_mcp_server.py` (stdio,
103 tools) -> `orbit_ros/nao/` session (`humanoid.py`: motion, A* navigation, transfers, cleaning, safety guard, stop
latch; `home_dock.py`: battery, dock and dashboard state; `viewpoint.py`: display camera; `nao_memory.py`: SQLite
memory) -> Webots extern controller on the port in `orbit_ros/ports.py` (default **21235**, URL
`tcp://127.0.0.1:21235/orbit_nao`; `orbit_webots.py` records the port Webots really opened in `.orbit_runtime.json`).
Plan-and-execute meta-tool in `orbit_ros/metatool/`. World generated from `orbit_ros/nao/house.py` by
`tools/make_house_world.py` (`--check` verifies). Dock lights and monitor: C controller
`webots/controllers/orbit_station/orbit_station.c` (gcc from the Webots ucrt64 toolchain, fix log #52, #73, #74).
One MCP controller per Webots port (per-port lock `.orbit_nao_webots_<port>.lock`).

## 3. Task register

| Area | Status | Evidence | Open |
|---|---|---|---|
| MCP server + 104 tools (60 robot, 44 server; 103 in the sweeps) | IMPLEMENTED AND VERIFIED | live sweeps `results_live/allcmds_20261205T162126Z`; `allcmds_20261206T035752Z` + `allcmds_resume_20261207T192526Z`: 103/103 called, 101 with a successful valid call (section 4) | return and recovery of a box failed once (section 4) |
| NAO + Webots house | IMPLEMENTED AND VERIFIED | `make_house_world.py --check` up to date; many live runs | — |
| Navigation (A*, replanning, rooms) | IMPLEMENTED AND VERIFIED | station cycle, cost trials, dashboard test (kitchen after 36 motions) | — |
| Obstacle handling: floor camera, sonar, no-go zones | IMPLEMENTED AND VERIFIED (detour), sonar cone offline only | detour around an unmapped 0.3 m box on open floor: 3 of 3 live (8 Dec, `results_experiments/detour_open_floor_20261208T023142Z`: camera saw the box 1.05-1.12 m ahead, 1 replan each, closest 0.41-0.47 m to the box centre, box moved <= 1 mm, end 0.26-0.27 m from the goal); no-go zones and stop latch live | a box in or next to a doorway is refused (correct: no path), not detoured |
| Box transfers + return | PARTIALLY IMPLEMENTED | matrix 4: 8/8, placement error 0.1-7.5 mm | #50, #51 untraced; settle retry #49 verified offline only |
| Six boxes over all 16 table routes (camera colour/slot) | PARTIALLY IMPLEMENTED | `box_routes_20261208T071818Z` 16 driven/12 verified, `T131553Z` 3/1, `T161410Z` 8/6 (0 falls); surveys 22/23, 21/22, 22/22, never a wrong colour | no run with all 16 routes verified; yellow never camera-confirmed after a move; #96, #97 fixes offline only |
| Box left in the hand / dropped box (#102) | IMPLEMENTED AND VERIFIED (held box, one live run) | `held_box_recovery_20261208T202009Z`: box held over the kitchen floor at process end, re-locked and returned to table 3 (0.3 mm, upright), 7/7 checks; cause diagnosis `drop_diagnosis_20261208T200042Z` (left sonar 0.664 m = table 4) | per-sonar guard live route run pending; a box on the floor is out of reach (reported, not recovered); not-lockable case unit-tested only |
| Room / whole-house cleaning | IMPLEMENTED AND VERIFIED | live coverage 95.5-97.9 % per room | coverage from brush path, not dirt sensors |
| Safety guard, stop latch, validation | IMPLEMENTED AND VERIFIED | safety runs, sweeps (all invalid-argument calls rejected) | — |
| Get up from lying on the back | KNOWN LIMITATION | fix log #20, #80; searches `getup_back_search_20261205/`, `getup_back_search_20261208/` (legsdrop family 0 of 16) | not solved; from the front works |
| Routines (dance, tai chi, sit, stand) | IMPLEMENTED AND VERIFIED | balance runs 5 Dec; 8 Dec 4 cycles after dance: tai_chi, sit_down, stand_up, smooth_motion turn_left_20 and dance 4/4 each (`routine_order_20261208T020326Z`); the single failures of 7 Dec did not recur (no code change) | test_grasp in that routine 3/4 (fix log #77) |
| Grasp test (`test_grasp`, extra finger closure) | IMPLEMENTED AND VERIFIED | fix log #77; live A/B `grasp_ab_20261208T015154Z` (old 0/6, new 6/6) and `grasp_ab_20261208T032926Z` (old 0/3, new 3/3), lift 0.063-0.070 m; routine cycles 3/4 | one routine-cycle failure (shoulder did not reach its target) |
| Charging dock, battery, auto return | IMPLEMENTED AND VERIFIED | `results_experiments/station_cycle_20261205T054352Z`; dock origin 0.3367 m on the new platform | — |
| Dock RGB rings (always lit), chest glow | IMPLEMENTED AND VERIFIED | fix log #73, `dock_led_anim_20261206T072335Z`, `chest_glow_20261206T072842Z` | — |
| Dock operations dashboard (0.40 x 0.25 m monitor, 1536 x 960 px since 8 Dec) | IMPLEMENTED AND VERIFIED | fix log #74, #75, #101; `dashboard_20261208T195546Z` 15/15 live checks on the new monitor; readability photographs 0.3-5 m before/after (`station_readability_before_20261208T194811Z`, `_after_20261208T195218Z`, `_fast_20261208T201035Z`); offline checker 18 screens, 332 strings, 0 problems | message shortening with "..." offline only; real-time factor difference not measured cleanly (single readings too noisy) |
| Live monitoring dashboard (`scripts/orbit_dashboard.py`, web page) | IMPLEMENTED AND VERIFIED | fix log #81, #82; `tests/test_dashboard.py` 13/13; live beside real Webots runs 8 Dec, `results_experiments/dashboard_live_20261208/` (12 screenshots, sizes 800-2560 px, 150 % zoom, 160 % text, no-data state, 60,000-event load test) | browser full-screen mode itself not captured headless; battery only with the home dock |
| Automatic visual evidence (`orbit_ros/auto_evidence.py`) | IMPLEMENTED AND VERIFIED | fix log #83; `tests/test_auto_evidence.py` 8/8; exit hook fired live for `graphs/runs/20261208T041935Z_orbit_mcp_server_15516/` and `20261208T042320Z_orbit_mcp_server_900/` (maps, timeline, annotated detection frame) | — |
| House lighting (bedroom/bathroom shadows) | IMPLEMENTED AND VERIFIED | fix log #72 | — |
| Port handling (#53, #65, #69-#71) | IMPLEMENTED AND VERIFIED | `port_isolation` rerun 27/27; single-source test for the port | — |
| Display camera, free camera, zoom | IMPLEMENTED AND VERIFIED | fix log #43, #56-#58, #61, #62 | — |
| Several Groq keys with failover | IMPLEMENTED AND VERIFIED | fix log #63, #64; retry 2 changed keys live | — |
| Box colour detection | IMPLEMENTED AND VERIFIED | every transfer since matrix 3 | — |
| YOLO object recognition (furniture) | KNOWN LIMITATION | 8 Dec live `results_experiments/yolo_live_20261208T033715Z`: go_to_object reached 8/8 targets; expected class only for television (tv 0.875) and potted plant (vase 0.29 after stepping back) = 2/8, with or without the step-back | YOLOv8n trained on photographs does not recognise the simulated sofa, armchair, dining table, fridge, bed, toilet |
| Bengali text instructions | IMPLEMENTED AND VERIFIED | cost trials (T6) | — |
| Voice input (Whisper) | IMPLEMENTED AND VERIFIED (one end-to-end run) | STT 5/5 `voice_stt_20261205T232532Z`; end to end `voice_e2e_20261208T041933Z`: both phrases transcribed exactly, go_to_room kitchen ok, measured (4.135, 5.712) in the kitchen, upright; answer matched the measured pose; Groq key failover seen | one end-to-end run only; robot-call count in that summary corrected (`CORRECTION_NOTE.md`, fix log #85) |
| Plan-and-execute meta-tool | IMPLEMENTED AND VERIFIED | cost runs, sweeps | repair/replanning only in unit tests: in the live run `plan_repair_20261208T032619Z` the model chose `on_fail: abort` and the executor aborted correctly, so repair was not exercised |
| Cost comparison experiment | IMPLEMENTED AND VERIFIED | 36 of 36 trials usable (main run + attempt 1 + retries 1, 2; `ATTEMPTS.md`); Table 7.5 rebuilt by `tools/cost_table.py`; all HTTP 429 records kept | — |
| Research papers + bibliography | IMPLEMENTED AND VERIFIED | `docs/report/bib/mybib.bib`, cited in Ch. 2 | — |
| Thesis PDF | IMPLEMENTED AND VERIFIED | `docs/report/thesis.pdf` (section 5) | — |
| AI-use declaration | EXCLUDED (author's decision, 6 Dec; confirmed 7 Dec) | AI appendix and both AI sentences of the student declaration removed from `declaration.tex`; original template kept in `docs/archive/ai_declaration/` (not in the PDF, the backup package or the public repo) | — |
| Software tests | IMPLEMENTED AND VERIFIED | 678 passed, 0 failed, 0 skipped (8 Dec, section 5) | no test carries the `live` marker; live checks are the scripts in `tools/live/` |
| Removal of TurtleBot/World2D code | IMPLEMENTED AND VERIFIED | fix log #60 | — |

## 4. Live sweep of all MCP tools

Latest full sweep, in two parts (all calls through the real MCP dispatch on the live Webots NAO):
- Part 1 `results_live/allcmds_20261206T035752Z` (6 Dec): every call up to and including `tour_house` (88 rows); the run
  stopped before `clean_house` and wrote no results.json.
- Part 2 `results_live/allcmds_resume_20261207T192526Z` (7 Dec, `all_commands_live.py --from-clean-house`, project
  venv): `clean_house` through the MetaTool, arm/manipulation, asynchronous, safety, home-station and internet sections;
  `merged_coverage.json` covers both parts, `SWEEP_REPORT.md` and `RUN_NOTE.md` give the details.

Result over both parts: **103 of 103 tools called; 101 with at least one successful valid call.** Valid calls 104 of 107
succeeded; invalid inputs 25 of 25 handled (rejected, refused, error or `admissible: false`); state checks 6 of 7 passed.
`clean_house` (quick) ok; `plan_and_execute` with the real provider ok, "fly to the moon" refused; red box transfer
table 1 -> 3 ok, placement error 0.3 mm. Failed: `return_chocolate_box` (no opposing finger contacts; box left upright on
table 3), then `recover_missing_boxes` (box still away, not recovered) and the state check "red box home again" (the
sweep first recorded it as passed because it only checked that the tool answered; corrected in RUN_NOTE.md and in the
script); `stand_up` from lying on the back (known limitation #20).

Not cited, kept: `results_live/allcmds_resume_20261207T170551Z`, a first part-2 run started by mistake with the system
interpreter, which lacks Pillow/OpenCV/Ultralytics; `choose_box_colour` and the transfer failed there for that reason
(its `RUN_NOTE.md`). In that run `tai_chi`, `sit_down` (balance guard) and `smooth_motion turn_left_20` also failed once;
the isolated live check `results_experiments/routine_order_20261207T215704Z` (rested and straight after `dance`) and
part 2 passed all three, so they are intermittent, not order-dependent. `test_grasp` passed in both 5 Dec sweeps and in part 2 but
failed in the first part-2 run and in both conditions of the isolated check (3 of 6 live attempts on 5-7 Dec): flaky.
Previous complete single-run sweep: `results_live/allcmds_20261205T162126Z` (5 Dec).

## 5. Tests, thesis, evidence

- Tests: `.venv\Scripts\python.exe -m pytest -m "not live" -q` on 8 Dec 2026 after the last code change: **678 passed,
  0 failed, 0 skipped** in 675 s (`logs/tests_20261208T204852Z_24200.json`). Previous: 597 of 597 on 7 Dec
  (`logs/tests_20261207T221850Z_10432.json`, console `results_live/pytest_final_20261207.log`).
- Thesis: `docs/report/thesis.pdf`, pdfLaTeX (MiKTeX), 57 pages, 15,459,933 bytes, SHA-256 `06c8d75c22ea1590...`, built
  7 Dec 20:28 CET; no undefined references. Figure 4.4 (dashboard) rebuilt from the 7 Dec live run by
  `tools/make_dashboard_figure.py` (sources and hashes in `station_dashboard.sources.json`). `pdftotext` scan: no AI
  declaration or AI appendix text; the only "artificial intelligence"/"AI" hits are the department name, the agentic-AI
  background section and bibliography titles. The PDF before the sentence removal is kept as
  `docs/archive/ai_declaration/thesis_20261206_before_ai_sentence_removal.pdf`.
- Evidence: `tools/build_evidence.py` (7 Dec): 101 files indexed in `evidence/EVIDENCE_INDEX.md`, 0 sources missing; every
  copy is hash-checked against its source; a destination that would change is first moved to `_superseded/`
  (one: the four-room coverage figure, replaced by the current thesis figure). Sweep entries are pinned to named runs.
  Since 9 Dec the images are kept in the central `screenshots/<category>/` folder (named `<run UTC time>_<name>`) and
  only logs and records stay in `evidence/`; the same 101 files, sources and hashes (rebuilt and compared).

## 6. Release: GitHub, website, folder, backup

- GitHub: commit `2f8df9c` pushed to https://github.com/mdakibrasel/ORBIT_ROS (main) on 7 Dec. A fresh clone has the same
  tree hash (`36883b97...`), contains the complete `webots/controllers/orbit_station/` folder and passed 597 of 597
  tests. Not in the public repo (author's decision): `docs/report/` (unsubmitted thesis) and `docs/archive/ai_declaration/`
  (listed in `.git/info/exclude`); `.env` (API keys) is git-ignored.
- Website: https://mdakibrasel.github.io/orbit-ros.html, commit `1501ffd` (Webots R2027a on all pages, dashboard, sweep and
  test cards, `dateModified` 2026-12-07); GitHub Pages built it and the served page equals the pushed file.
- Folder rename to `ORBIT_ROS_v1.00_RUN`: NOT DONE. Windows refused it ("access denied") while VS Code and the agent
  session had the folder open. The project has no absolute path to its own folder name, so the rename is safe:
  close VS Code, then run `..\RENAME_TO_ORBIT_ROS_v1.00_RUN.ps1` (checks for running processes, renames, tests the venv).
- Report backup: `..\ORBIT_ROS_report_backup_20261207T222433Z` (+ `.zip`, SHA-256 `d9297833...`): 689 files in
  MANIFEST.txt; the folder and the zip were checked against every manifest hash, the PDF is identical to
  `docs/report/thesis.pdf`, all 27 result paths cited in the thesis are present, no AI-declaration file or text.
- Full-project archive: `..\ORBIT_ROS_v1.00_full_archive_20261207T222744Z\` (zip SHA-256 `0159d4e1...`, 9358 files,
  5,093,745,392 bytes, with `.git`; excluded: `.venv`, caches, lock files and `.env`). Independent check
  (`VERIFICATION.json`): archive hash, CRC of every entry, every entry hash against `SHA256SUMS.txt`, originals unchanged,
  no project file missing, full restore with all 9358 files re-hashed: passed. Contains the private AI-declaration
  archive (author's copy). Snapshot taken before this section was written.

## 7. Known bugs and limitations

Fix log `docs/FIX_LOG_20261204.md` (#1-#75). Open: #20 stand up from the back; #50, #51 transfer failures untraced;
#49 settle retry offline only; #47 provider-400 resample not re-triggered live; 7 Dec: `return_chocolate_box` missed
the grasp once after a successful transfer (no opposing finger contacts, untraced); `test_grasp` flaky (3 of 6 live
attempts on 5-7 Dec passed); `tai_chi`, `sit_down` and `smooth_motion turn_left_20` each failed once in 4 live attempts
on 7 Dec (balance guard / joint tracking; the robot stayed upright). Not shown live: detour around an
unmapped obstacle, voice input, repair/replanning, YOLO. No physical NAO; no ROS 2 at run time (not integrated; future work).
