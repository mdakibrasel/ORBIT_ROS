# Dashboard self-test on the restored 512 x 320 monitor (7 Dec 2026)

`station_00.png` ... `station_17.png` were saved by `orbit_station.exe` itself (ORBIT_STATION_SELFTEST) from the
Display (`wb_display_image_copy` + `wb_display_image_save`) after the monitor was restored to its original size
(0.40 x 0.25 m, 512 x 320 px; fix log #75). The values on these screens (for example 591/591, 65 tools) are the
controller's built-in TEST_STATES fixtures, NOT live state; they exist to check layout, fitting and clipping in every
phase. The images show the linearised values sent to the Display, so they look darker than the screen in the 3D view.
Simulation was stepped by a bare extern controller (no motion) until all 18 screens were saved (43.9 s simulated).
