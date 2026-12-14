# ORBIT NAO project audit (2026-12-04)

How to read this audit:
- A feature counts as **verified** only when it ran live in Webots R2027a (`orbit_house.wbt`, port 1235) through the product tools, with no teleporting by product code.
- Setup scripts may place the robot or boxes between trials. They also simulate "someone moved a box".
- The unit-test suite (`python -m pytest tests`) uses the kinematic fake simulator and synthetic inputs. It checks the code, but it is **not** counted as evidence here.

## 1. Verified live

### Navigation and walking

| Feature | Live evidence |
|---|---|
| Table routes in any order (`visit_tables`) | Route 1 → 3 → 1 → 4 → 1 → 2 → 1: all 7 legs ok, 697 motions, 0 collisions, 0 teleport fallbacks, final error 0.26 m (tolerance 0.35 m) |
| Camera navigation (`vision_nav.py`, lower head camera before every stride) | Clear floor: 30 frames, 0 false detections. Floor → carpet: 27 frames, 0 false detections. Unmapped 25 cm box, camera only: found at 0.81–0.92 m, 1 replan, detour, goal reached. Same with all sensors: same result. 0 collisions in every trial |
| Sonar + camera fusion | A sonar echo is dismissed only when the camera saw open floor past it from the same pose. Live: the coffee-table echoes that had caused 3 needless replans are now dismissed (1 per run), and the real box is still found by the camera |
| Adaptive walking speed | Same routes as before: clear floor 64.0 s → 44.7 s; detour 160.6 s → 83.0 s. The long stride was used 9–10 times per walk with no falls once it was restricted to follow a normal stride. Normal stride at 1.2× (4.88 cm/s); 1.0× while carrying and on table approaches |

### Box handling and memory

| Feature | Live evidence |
|---|---|
| Missing-box recovery (`recover_missing_boxes`) | Setup moved the blue box of table 1 onto table 3 without the robot. The robot confirmed it missing: the camera picture of table 1 showed 0 blue boxes on its slots, matching the measurement. It noted that memory disagreed ("moved without the robot"), fetched exactly that box from table 3, and placed it at its original spot with **0.4 mm** error. The box was undisturbed afterwards. Memory then read table 1, on_table, destination 1, and memory matched the simulation for every box. Table 2 (nothing missing): 0 motions |
| Post-placement check | When the step back disturbed a placed box (runs before the arm-tuck fix), the transfer reported failure and memory recorded the box as "unverified" at its real position, not at the earlier one |
| Chocolate-box transfer | Red 1 → 3: 1.7 mm. Blue 3 → 1 (in recovery): 1.1 mm and 0.4 mm |

### Body and sensors

| Feature | Live evidence |
|---|---|
| Lighting / shadows | Light fixtures no longer cast shadows; the bulbs do. Mean brightness 0.56–0.69, ≤ 2.8 % dark pixels, ≤ 0.5 % blown out |
| `dance` | 12.5 s, 0.2° tilt, +6.0 cm centre-of-mass margin, ends standing |
| `tai_chi` | 51.5 s, 41.9° peak tilt (limit 45°), ends standing |
| `sit_down` → `stand_up` | Crouch/rest sit: 3.2 s, 0.1° tilt, +5.8 cm margin. Passed twice in a row |
| `lie_down` (reaching the floor) | Ends lying on the back, torso 0.056 m from the floor |
| NAO sensors | FSRs read 25.3 N per foot; the IMU orientation conventions were measured |

### Conversation (Groq `openai/gpt-oss-120b`, real MCP server, live Webots)

Typed input:

| Input | Live result |
|---|---|
| Bengali "where are you?" | Called only `get_pose`; answered in Bengali with the real position |
| Turkish "go to the kitchen" | Walked to the kitchen; answered in Turkish |
| English follow-up "go back to where you were before" | Resolved from the history; walked back |
| Mixed Bengali + English "which table is the red box on?" | Called `object_locations`, no motion. Answered in Bengali that there is a red box on each of tables 1–4, and asked which one was meant |
| Hungarian "move the box over" | Asked which box and which tables; no tool call |
| Hungarian "what can you do?" | Answered in plain words; no tool call |

The answer language was right in 6 of 6 turns.

Speech services (real Gemini TTS and Groq Whisper, **machine-generated speech, not a human voice**):
- Turkish and English were detected correctly.
- Bengali was detected as **Hindi**. This led to the `ORBIT_VOICE_LANGUAGES` re-check, which is not yet re-tested on Bengali audio because the Gemini TTS free quota is exhausted.

## 2. Partially working / limits found live

| Item | State |
|---|---|
| Step back after placing at table 1 | The box is now safe: the hand is tucked in first. The second step back still reports "no progress"; a robot part touches the table's front edge at tabletop height. Under investigation |
| Getting up from the floor | Works from the crouch. From the back or front it fails, and the tool says so; `lie_down` is gated behind `experimental=true` |
| Spoken replies in Bengali, Turkish and Hungarian | Need Windows voices for those languages or cloud TTS quota. Default Windows has only English voices |
| Free-tier token limit | Groq allows 8,000 tokens per minute, but all 102 tools are ~12,200 tokens. Fixed: the model picks ≤ 8 tools per turn from a one-line catalogue |
| 12 table → table pairs with returns | Running live (see section 4) |

## 3. Not possible on this model (measured)

**Sitting on the floor.** With the torso upright, the hip cannot pass about −88°. Every floor-sit attempt either stayed in the squat or tipped over backwards. The crouch is used as the sit.

## 4. Pending live checks

- All 12 transfer pairs (every colour) with returns.
- Your own spoken commands through the microphone; this needs a human speaker.
- The Bengali speech re-check, after the TTS quota resets.
