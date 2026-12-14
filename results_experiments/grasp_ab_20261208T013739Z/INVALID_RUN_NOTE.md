# Invalid run (kept, not cited)

This run started right after `results_live/return_repro_20261208.log`, whose last entry (a return) stopped while the
robot carried the red box of table 1. A new controller process does not know about that carry, and `load_scene` does
not release a box held in the fingers: a direct check afterwards (8 Dec 01:51 UTC) found the box at (6.989, 2.916,
z 0.379), 2.5 cm from the right hand's connector (presence 1, not locked), with the robot in the bedroom.
So the right hand held a box during this run. In the grasp A/B test 11 of 12 calls failed with "the test prop moved
away before the grasp attempt" (the prop is spawned at the hand, where the box was). The run was stopped and Webots
restarted with a fresh world; the tests were repeated from a clean scene.
