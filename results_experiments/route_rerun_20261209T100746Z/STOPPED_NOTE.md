# route_rerun3: stopped after a real failure (9 Dec 2026, 11:17 UTC)

- Code: approved code of 9 Dec 09:43 (#110 reverted, #111, #117), before fix log #122.
- Step 1, route 2->1 blue: FAILED and valid evidence. The turned #117 pickup stance (+32 deg) brought the green box
  (next slot, 9 cm to the right) under the right forearm; RWristYaw touched and tipped it. This led to fix #122.
- Step 2, route 2->2 purple: verified ok, but run on pre-#122 code. Not counted in the final results.
- Steps 3-5, red routes: skipped by the test script itself (two upright red boxes on table 2, so the box is ambiguous).
- Route 1->4 yellow was running when the run was stopped deliberately: its code was out of date. No box was carried at
  the stop. The boxes were then reset (results_experiments/box_reset_20261209T111754Z.json: 4 boxes moved home).
- This run has no summary.json because it was stopped before the end.
