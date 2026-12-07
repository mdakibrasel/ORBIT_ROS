# Run note (written 2026-12-07 after the run; the run's own files are unchanged)

This resumed sweep (`all_commands_live.py --from-clean-house --merge-with results_live/allcmds_20261206T035752Z`) was
started with the system interpreter `C:\Users\mdaki\AppData\Local\Programs\Python\Python314\python.exe` instead of the
project's `.venv\Scripts\python.exe`. The system interpreter lacks Pillow, OpenCV and Ultralytics
(`requirements-vision.txt`); the project venv has them.

Consequence: `choose_box_colour` (status error: "image colour detection dependencies missing") and
`transfer_chocolate_box` red 1 -> 3 (failed: "camera could not confirm the red box ... dependencies missing") failed
because of the interpreter, not because of the robot. The box never moved, so `return_chocolate_box` and the
`object_locations` "red box home again" check passed trivially. These rows are NOT evidence about the robot's vision or
transfers.

All other rows do not import the vision packages and are kept as recorded, including the genuine failures
`tai_chi` and `sit_down` (stopped by the balance guard, stance_settled false, after `dance`), `smooth_motion
turn_left_20` (RHipRoll 0.14 rad off target), `test_grasp` (prop not held) and `stand_up` after `lie_down` (known
limitation, fix log #20).

The tail was rerun with the project venv; see the next `allcmds_resume_*` folder.
console.log is a copy of results_live/resume_console_20261207.log (the run's console output).
