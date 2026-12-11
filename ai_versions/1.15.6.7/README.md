# Firmware 1.15.6.7

Upgraded from `1.15.6.6` (via Web Chat).

**Compile Status:** PASSED for arduino:avr:mega

## Notes & Changes
### Frame-by-Frame Failure Log (Video vs. Telemetry)

Note: Video time lags the `session_data.json` log clock (`t`) by ~`7.8 s` (e.g., video `00:02.0` ≈ log `00:09.8`).

| Video Time | Log Time (`t`) | Visual Observation (`quad_4panel.mp4`) | Telemetry & Code Correlation |
| --- | --- | --- | --- |
| **00:02.7–00:03.0** | `10.47s–10.56s` | Bot crosses the ~6 cm white gap (`0000` block) on the opening straight cleanly, then resumes `FOLLOW` with **no `$CODE` emitted**. | `FOLLOW -> LOST` (`10.47s`), then `LOST -> FOLLOW` only **63 ms** later (`10.53s`). In `runLost()` (`LP_GAP_PROBE`), `cDist` reached ~`26` ticks when the exit line appeared, hitting the early-exit guard `if (cDist >= 18 && cDist < 29 && isCenterExitLine())` before Row 2 (`TICKS_GAP_ROW2_START = 29`) ever sampled.

 |
| **00:03.2–00:05.4** | `11.02s–13.20s` | Bot hits T-junction, drives **far past the crossbar** into empty white space, pivots CW in air, reverses, and times out to `LOST`. | `JPROBE` started at `encL=379, encR=423`. At **00:03.33** (`encL=462, encR=510`, **`+85 ticks`**), the drive axle is **dead-center on the crossbar**. Because `TICKS_JUNC_PROBE_DIST = 192`, it drove another ~110 ticks past the junction before stopping (`JALIGN -> PIVOT` at `11.39s`).

 |
| **00:06.0–00:08.4** | `13.75s–16.17s` | Returns to T-junction, again overshoots by ~12 cm in `JPROBE`, catches line on reverse swing (`00:08.0`), then **freezes dead on the line for 500 ms** before timing out to `LOST`. | At `15.94s–16.17s`, `pos = 4007–4276` (`err = +574`, `vis = 1`), `dir = STP/STP`, `encL = 974, encR = 966` (zero movement). In `ST_PIVOT` Phase 3, `strictlyCentered` demands `

 |
| **00:11.8 & 00:16.5** | `19.53s` & `24.27s` | Crosses straight gap/break and **immediately spins in place** instead of probing straight across. | `FOLLOW -> LOST` immediately outputs `REV 172 / FWD 106` (`LP_SEARCH1`). `LP_GAP_PROBE` was skipped because `centeredFollowCount` resets to `0` instantly on a single tick where `

 |
| **00:17.4–00:20.0** | `25.20s–27.59s` | **90° Right turn:** Bot detects corner cleanly (`FOLLOW -> JPROBE`), drives ~15 cm straight past the corner into white tile, pivots in empty space, times out to `LOST`. | `JPROBE` runs full `192` ticks (`encL: 2400 -> 2654`, `encR: 3560 -> 3796`). Frame `00:17.67` (`+105` ticks) already shows the drive axle past the corner; by `00:18.00` the entire chassis has cleared the turn.

 |
| **00:21.3** | `29.11s–29.16s` | Operator repositions bot onto tape; wheels free-spin briefly in air and emit a **false `$CODE,1111**` in **16 ms**, locking `MS_PACE_TO_ZERO (target=30000 ms)`. | `FOLLOW -> DECODE` (`29.109s`) -> `$CODE,1111` (`29.125s`) -> `DECODE -> FOLLOW` (`29.156s`). Free-spinning wheels ran ~1,700 ticks/s and burned through `TICKS_BLOCK_6CM = 63` in 37 ms with no minimum-duration sanity check.

 |
| **00:25.5–00:27.7** | `33.27s–35.42s` | **90° Right turn:** Same `192`-tick overshoot past the corner (`00:26.0`), spinning in empty space until guided back. | Identical `TICKS_JUNC_PROBE_DIST = 192` overshoot; also `JALIGN` (50 ms) didn't kill forward inertia, causing `spinEncoderSyncGuarded` to slam `FWD 99 / REV 189` (`33.94s`).

 |
| **00:31.2–00:33.6** | `38.98s–41.27s` | **90° Right turn:** Drive axle crosses corner at **00:31.67** (`+95` ticks), then drives another ~100 ticks past it (`00:32.00`), clips line edge once (`39.92s`), then spins backwards away from the line for 1.25 s until timeout. | `ST_PIVOT` Phase 3 blindly calls `spin(-pivotDir, 124)` forever when `!lineVisible` after braking off the line (`40.02s–41.27s`).

 |
| **00:36.0 & 00:40.0** | `43.76s` & `47.75s` | Hits code block going down (`00:36.0`) and again returning (`00:40.0`); **fails to enter `DECODE` both times**, steers off into `LOST`. | Straight-line steady-state error before the block was `err = -461` to `-499` (`43.2s–43.5s`) and `-762` (`47.66s`). `entryAligned` requires `

 |
| **00:38.2–00:39.5** | `45.64s–47.28s` | Obstacle U-turn pauses 400 ms cleanly, then **overshoots 180°** to ~215° (`287` ticks) and has to reverse back to catch the line at `~240` ticks. | `TICKS_UTURN_BLIND = 200` and `near180 = 270` assumed `316` ticks/180° (`11.0 ticks/cm`), whereas the robot's actual 180° spin is **`~240` ticks (`~8.65 ticks/cm`, `1.333 ticks/deg`)**.

 |
| **00:41.6–00:46.7** | `49.41s–54.45s` | **90° Left turn:** Detects corner cleanly (`49.41s`), axle hits corner at **00:42.00** (`+95` ticks), drives straight past it by a full body length (`00:42.33`), pivots left in empty tile, enters `LOST` -> `STOP`. | Exact same `TICKS_JUNC_PROBE_DIST = 192` overshoot (`encL: 8850 -> 9039`, `encR: 11110 -> 11294`) plus `FWD 99 / REV 189` initial pivot kick.

 |

---

### Root Causes & Fixes Applied

1. **Encoder Scale & Axle-to-QTR Distance Miscalibrated (`11.0` -> `8.65 ticks/cm`, `192` -> `88` ticks):**
* **Proof:** Across the obstacle 180° U-turn (`46.06s–47.17s`), a 60 cm floor-tile traversal (`44.41s–45.45s`), and four separate 90° turns (`00:03.33`, `00:17.67`, `00:31.67`, `00:42.00`), the real kinematics are **`~8.65 ticks/cm`** (`~240 ticks` per 180°, `1.333 ticks/deg`) and the drive axle lands dead-center on a 90° corner at **`~94 ticks`** — less than half of `TICKS_JUNC_PROBE_DIST = 192`.


* **Fix:** Set `TICKS_JUNC_PROBE_DIST = 88` (with 20 ms active reverse braking + 50 ms dead stop in `ST_JUNC_ALIGN` so forward velocity hits zero right on the corner), scaled `ST_JUNC_PROBE` straight-leg detection (`jDist >= 28` / `32`), restricted `jSeenL`/`jSeenR` latching to `jDist <= 34`, and recalibrated all `UTURN`, `PIVOT`, `ANGLE_SCAN`, `DECODE`, and `LP_GAP_PROBE` tick windows to `8.65 ticks/cm` / `1.333 ticks/deg`.


2. **Pivot Overshoot, Initial Torque Kick & Phase 3 Static-Friction Deadlock:**
* **Fix:** Reduced `spinEncoderSyncGuarded()` gain from `magDiff * 3 (±45)` to `magDiff * 2 (±28)` so wheels don't kick `99 vs 189` at pivot start; lowered `ST_PIVOT` slowdown to `78` ticks (~59°) and overshoot reversal to `165` ticks (~124°); widened Phase 3 settle to `|err| <= 550` (`5` ticks), strengthened micro-jog to 50% duty at PWM `108` so it overcomes static friction, and added a 350 ms reversal guard if `!lineVisible` in Phase 3.


3. **Code-Block Detection Blocked by Over-Strict `entryAligned`, `!outerStrong`, Wrong Tick Windows & `LP_GAP_PROBE` Early Exit:**
* **Fix:** Relaxed `entryAligned` (`|err| <= 750`, `|corr| < 85`, `centeredFollowCount >= 12` with smooth `-2` decay instead of instant zeroing) and `followCenteredAtLost` (`>= 5`) so normal `±400–500` straight-line tracking no longer blocks `DECODE` or `LP_GAP_PROBE`.
* Removed `!outerStrong` from `isLeftHalfWideTrigger()` / `isRightHalfWideTrigger()` (relying on the outboard IR guards instead) and allowed S0..S2 / S5..S7 core matches so 3 cm half-blocks still trigger with a 3–5 mm lateral offset.
* Tightened `isCenterExitLine()` `medCenter` to `activeCount <= 3` so a 4-sensor Row-2 block isn't discarded as an exit line.
* Fixed `LP_GAP_PROBE` early exit to only abort on sub-2.1 cm glitches (`cDist < TICKS_GAP_ROW_3CM`) so `0000` (and `0001`/`0010`/`0011`) sample both rows before exiting.
* Added a `65 ms` minimum duration + `>= 3` samples/row guard in `ST_DECODE_CODE` to block false `$CODE,1111` emissions from free-spinning wheels in air.
* Lowered `MIN_LINE_CONTRAST` from `250` to `220` to reduce brief dropouts under your narrow calibration span (`143–199`; physically lowering the QTR bar to 3–5 mm above the floor will also raise spans above `400+`).





---

### Complete Ready-to-Compile Arduino Mega 2560 Firmware
