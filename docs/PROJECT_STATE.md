# ORBIT ROS: project state record

Last updated: 2026-12-07 (UTC). Central continuity record: give this file to a new session and update it at every
milestone. Status words: IMPLEMENTED AND VERIFIED, IMPLEMENTED BUT NOT VERIFIED, PARTIALLY IMPLEMENTED,
NOT IMPLEMENTED, KNOWN LIMITATION.

## 1. Identity

- System: **ORBIT ROS v1.00** (`VERSION` file, MCP server and chat banners). Thesis title (exact): "Application of Large
  Language Models to Control Robots in a Simulation Environment" (BME VIK template, English). Author: Md Akib Rasel.
- Robot: simulated NAO humanoid in a furnished house, Webots **R2027a** only (no physical robot). ROS 2 is not used at
  run time for the NAO.
- Project folder: `C:\Users\mdaki\Desktop\LLM_Robot_Project\ORBIT_ROS_v1.0.0_RUN` (earlier `ORBIT_ROS_v0.16.2_RUN`).
  Planned name `ORBIT_ROS_v1.00_RUN`: not yet renamed, see section 6.

## 2. Architecture (short)

AI client (Claude Desktop / VS Code / `orbit_chat.py` / `voice_chat.py`) -> MCP server `orbit_mcp_server.py` (stdio,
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
| MCP server + 103 tools | IMPLEMENTED AND VERIFIED | live sweeps `results_live/allcmds_20261205T162126Z`; `allcmds_20261206T035752Z` + `allcmds_resume_20261207T192526Z`: 103/103 called, 101 with a successful valid call (section 4) | return and recovery of a box failed once (section 4) |
| NAO + Webots house | IMPLEMENTED AND VERIFIED | `make_house_world.py --check` up to date; many live runs | — |
| Navigation (A*, replanning, rooms) | IMPLEMENTED AND VERIFIED | station cycle, cost trials, dashboard test (kitchen after 36 motions) | — |
| Obstacle handling: floor camera, sonar, no-go zones | PARTIALLY IMPLEMENTED | floor-camera check live; no-go zones and stop latch live; sonar cone offline only | detour around an unmapped obstacle never shown live |
| Box transfers + return | PARTIALLY IMPLEMENTED | matrix 4: 8/8, placement error 0.1-7.5 mm | #50, #51 untraced; settle retry #49 verified offline only |
| Room / whole-house cleaning | IMPLEMENTED AND VERIFIED | live coverage 95.5-97.9 % per room | coverage from brush path, not dirt sensors |
| Safety guard, stop latch, validation | IMPLEMENTED AND VERIFIED | safety runs, sweeps (all invalid-argument calls rejected) | — |
| Get up from lying on the back | KNOWN LIMITATION | diagnosis `results_experiments/getup_back_search_20261205/`, fix log #20 | not solved; from the front works |
| Routines (dance, tai chi, sit, stand) | IMPLEMENTED AND VERIFIED | balance runs 5 Dec, sweeps | — |
| Charging dock, battery, auto return | IMPLEMENTED AND VERIFIED | `results_experiments/station_cycle_20261205T054352Z`; dock origin 0.3367 m on the new platform | — |
| Dock RGB rings (always lit), chest glow | IMPLEMENTED AND VERIFIED | fix log #73, `dock_led_anim_20261206T072335Z`, `chest_glow_20261206T072842Z` | — |
| Dock operations dashboard (original 0.40 x 0.25 m, 512 x 320 monitor) | IMPLEMENTED AND VERIFIED | fix log #74, #75; `results_experiments/dashboard_20261207T191957Z` (15/15 live checks on the restored screen), self-test `dashboard_selftest_512_20261207` (18 screens) | — |
| House lighting (bedroom/bathroom shadows) | IMPLEMENTED AND VERIFIED | fix log #72 | — |
| Port handling (#53, #65, #69-#71) | IMPLEMENTED AND VERIFIED | `port_isolation` rerun 27/27; single-source test for the port | — |
| Display camera, free camera, zoom | IMPLEMENTED AND VERIFIED | fix log #43, #56-#58, #61, #62 | — |
| Several Groq keys with failover | IMPLEMENTED AND VERIFIED | fix log #63, #64; retry 2 changed keys live | — |
| Box colour detection | IMPLEMENTED AND VERIFIED | every transfer since matrix 3 | YOLO optional, never used in an experiment |
| Bengali text instructions | IMPLEMENTED AND VERIFIED | cost trials (T6) | — |
| Voice input (Whisper) | IMPLEMENTED BUT NOT VERIFIED | unit tests only | never tried live |
| Plan-and-execute meta-tool | IMPLEMENTED AND VERIFIED | cost runs, sweeps | repair/replanning only in unit tests |
| Cost comparison experiment | IMPLEMENTED AND VERIFIED | 36 of 36 trials usable (main run + attempt 1 + retries 1, 2; `ATTEMPTS.md`); Table 7.5 rebuilt by `tools/cost_table.py`; all HTTP 429 records kept | — |
| Research papers + bibliography | IMPLEMENTED AND VERIFIED | `docs/report/bib/mybib.bib`, cited in Ch. 2 | — |
| Thesis PDF | IMPLEMENTED AND VERIFIED | `docs/report/thesis.pdf` (section 5) | — |
| AI-use declaration | EXCLUDED (author's decision, 6 Dec; confirmed 7 Dec) | AI appendix and both AI sentences of the student declaration removed from `declaration.tex`; original template kept in `docs/archive/ai_declaration/` (not in the PDF, the backup package or the public repo) | — |
| Software tests | IMPLEMENTED AND VERIFIED | 597 passed, 0 failed, 0 skipped (7 Dec, section 5) | no test carries the `live` marker; live checks are the scripts in `tools/live/` |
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

- Tests: `.venv\Scripts\python.exe -m pytest -m "not live" -q` on 7 Dec 2026 after the last code change: **597 passed,
  0 failed, 0 skipped** in 428 s (`logs/tests_20261207T221850Z_10432.json`, console `results_live/pytest_final_20261207.log`).
- Thesis: `docs/report/thesis.pdf`, pdfLaTeX (MiKTeX), 57 pages, 15,459,933 bytes, SHA-256 `06c8d75c22ea1590...`, built
  7 Dec 20:28 CET; no undefined references. Figure 4.4 (dashboard) rebuilt from the 7 Dec live run by
  `tools/make_dashboard_figure.py` (sources and hashes in `station_dashboard.sources.json`). `pdftotext` scan: no AI
  declaration or AI appendix text; the only "artificial intelligence"/"AI" hits are the department name, the agentic-AI
  background section and bibliography titles. The PDF before the sentence removal is kept as
  `docs/archive/ai_declaration/thesis_20261206_before_ai_sentence_removal.pdf`.
- Evidence: `tools/build_evidence.py` (7 Dec): 101 files indexed in `evidence/EVIDENCE_INDEX.md`, 0 sources missing; every
  copy is hash-checked against its source; a destination that would change is first moved to `evidence/_superseded/`
  (one: the four-room coverage figure, replaced by the current thesis figure). Sweep entries are pinned to named runs.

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
unmapped obstacle, voice input, repair/replanning, YOLO. No physical NAO; no ROS 2 at run time for the NAO.
