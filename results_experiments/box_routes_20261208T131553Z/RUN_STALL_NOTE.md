# box_routes_20261208T131553Z (box_routes3): stalled in route planning 14:40:32 to about 15:40 UTC

The process was not stopped (stopping it was refused without the user's permission). The planner returned after about an hour, the run continued and ended normally at 15:43:45; `summary.json` and `surveys.json` were written then.

- Routes completed and recorded in `steps.jsonl` (all real, kept as they are):
  1. blue 2 -> 1: placed in slot 7 of table 1, 7.6 mm. The camera did not confirm it (end of the row outside the frame; fixed later by the head aim of fix log #93).
  2. green 1 -> 1: slot 6, 7.6 mm. Verified by camera.
  3. orange 1 -> 2: first attempt stopped by the safety monitor (right wrist touched the green box in slot 2 while placing in slot 1). The retry placed it in slot 1 at 2.4 mm. During this the red box in slot 0 was knocked off the table (moved 0.394 m, tipped) and green moved 5.7 cm. Not verified (fix log #97).
  4. to 7. purple 2 -> 2 and 2 -> 3, two calls each: all rejected in about 1 s with "red chocolate box is tipped over" (fix log #96).
- After that the old planner searched for a chain that could not exist (fix log #98). The last event was at 14:40:32. The process kept a CPU core busy with no output (checked 14:42:48 and 14:43:11: about 22 s of CPU per 20 s) until the search returned.
- Final result (summary.json): 3 routes driven, 1 verified, 31 transfer calls, 13 routes failed (all later calls rejected because of the tipped red box, #96), 0 falls; camera initial 24/24, final 21 correct of 22, 1 missed, 1 extra.
