# Firmware 1.15.6.4

Upgraded from `1.15.6.3` (via Web Chat).

**Compile Status:** PASSED for arduino:avr:mega

## Notes & Changes
Analyzed run_meta.json:L1-8
Analyzed config.json:L1-26
Analyzed session_data.json:L1
Analyzed media_1796923614119_4b07da01.mp4
Analyzed media_1796923614131_81ff7c6d.mp4
Analyzed 1.15.6.3.ino:L1-800
Analyzed 1.15.6.3.ino:L801-1600
Analyzed 1.15.6.3.ino:L1601-2100
Analyzed 1.15.6.3.ino:L2101-2900

### 1. Frame-by-Frame Video & Telemetry Analysis (`1.15.6.3_Test-5`)

Correlating `quad_4panel.mp4`, `cam_and_telemetry.mp4`, [session_data.json](file:///c:/Users/LENOVO/Downloads/test/session_data.json), [config.json](file:///c:/Users/LENOVO/Downloads/test/config.json), and [1.15.6.3.ino](file:///c:/Users/LENOVO/Downloads/test/1.15.6.3.ino):

| Timestamp (`mm:ss.s` / `t`) | Visual & Telemetry Observation | Root Cause |
| :--- | :--- | :--- |
| **00:00.9–00:10.9** (`t=9.91s–10.86s`) | During straight `FOLLOW`, `encL` counts positive (`9 -> 354`, `+345`) while `encR` counts **negative** (`-13 -> -357`, `-344`). Later during `PIVOT` (`seq 56–65`, `115–118`, `136–148`), `encR` **always decrements** regardless of whether `dirR` is `FWD` or `REV`. | `encR` is inverted/single-channel negative (`encRightInvert=1` in [config.json](file:///c:/Users/LENOVO/Downloads/test/config.json) with `ENC_R_B` reading constant HIGH), so signed `lTicks - rTicks` doubles during forward travel. |
| **00:10.92–00:12.05** (`t=10.92s–12.05s`, cam `00:02.2–00:04.2`) | Turn 1 (`FOLLOW -> JPROBE -> JALIGN -> PIVOT`): `JPROBE` exits in `15 ms` (`vis=0`), `JALIGN` reverses `95` PWM (`t=11.06s`, `vis=0`), then `PIVOT` (`pivotDir=-1`) sweeps `pos=704 -> 5705` (overshoot past `3500`), reverses (`FWD 132, REV 132`), and exits `PIVOT -> FOLLOW` at `pos=2440 -> 3532` (`t=12.05s`) with a `2930` wobble. | `ST_PIVOT` Phase 3 settles only `24 ms` within `±450` (allowing exit while `filteredPosition` lags behind actual heading). |
| **00:14.09–00:14.48** (`t=14.09s–14.48s`, cam `00:05.8–00:06.6`) | `PACE_OUT` `UTURN -> FOLLOW` exits at `t=14.09s` (`pos` jumps immediately to `6981, vis=0` at `t=14.14s`), forcing `FOLLOW -> LOST` until `14.48s`. | `ST_UTURN` Phase 2 exits with `abs(position - 3500) <= 1500` after `3` ticks (`6 ms`) while yaw inertia is still high. |
| **00:15.13–00:16.47** (`t=15.13s–16.47s`, cam `00:07.0–00:08.8`) | **Turn 2 failure:** `FOLLOW -> JPROBE` (`t=15.13s`) runs `109 ms`, then `JALIGN` reverses `18` ticks (`t=15.23s–15.42s`, `pos=4827, vis=0`), `PIVOT` (`t=15.42s–16.16s`) exits at `pos=3783` (`t=16.16s`), and the bot immediately slides off to **`pos=4442 -> 4657 -> 4827` (`err=1016..1388`)**. | 1. `JPROBE` advanced `~40` ticks (`encL: 564 -> 604`) while `JALIGN` only reversed `18` ticks, leaving the robot past the turn.<br>2. `ST_PIVOT` exited at `pos=3783` (`<=450` window) while diagonally skewed across the line (`24 ms` settle, no `runs == 1` check). |
| **00:16.47–00:18.33** (`t=16.47s–18.33s`, cam `00:08.8–00:10.7`) | **False double-pivot + `72 PWM` left twist:** `313 ms` after `PIVOT -> FOLLOW`, `pos=4827` (`err=1388 < 1400`, `irL=0, irR=0`) trips a **second false `JPROBE`**. In `JPROBE` (`seq 129`, `t=16.48s`), motors command **`dirL=FWD, pwmL=85 | dirR=FWD, pwmR=157`**, twisting the robot sharply left before entering `JALIGN -> PIVOT` (`t=16.77s–18.31s`), spinning a full loop until `PACE_RETURN` triggers at `t=18.33s`. | 1. `driveStraightEncoderSync()` (`1.15.6.3.ino:644`) uses signed `lTicks - rTicks`, which grows at `2x` speed because `encR` counts negative, saturating `pwmAdj = +40` (`85 vs 157` PWM).<br>2. `JUNC_COOLDOWN_MS = 280` and `abs(position - 3500) < 1400` in `branchCandidate` (`1.15.6.3.ino:2095`) fire during diagonal post-pivot recovery. |

---

### 2. Fixes Applied

1. **Fixed `driveStraightEncoderSync()` / `driveStraightEncoderSyncGuarded()` Encoder-Sign Twist (`85 vs 157` PWM):**
   - Changed straight-drive sync to compare travel **magnitudes** `abs(lTicks - startL) - abs(rTicks - startR)` instead of signed `lTicks - rTicks`, eliminating the `72 PWM` left pull in `ST_JUNC_PROBE`, `ST_DECODE_CODE`, and `LP_GAP_PROBE`.
2. **Matched Slow Reverse in `ST_JUNC_ALIGN` to Actual `JPROBE` Overshoot:**
   - Saved `jprobeTravelTicks = calcEncoderTravel(jprobeStartL, jprobeStartR)` in `evaluateJunction()`.
   - In `ST_JUNC_ALIGN`, after a `25 ms` stop, reverses slowly with magnitude-synced `-JUNC_REV_PWM` (`95` PWM) for `constrain(jprobeTravelTicks + 4, 16L, 32L)` ticks (capped at `JUNC_REV_TIMEOUT_MS = 260 ms`), then holds `stopMotors()` for `30 ms` before spinning in place.
3. **Strict In-Place Center Alignment in `ST_PIVOT` Before Moving Ahead:**
   - Phase 0 requires `centerCleared && (spinTicks >= 55 || elapsed >= 220)` to prevent early corner lock.
   - Phase 1 triggers Phase 2 braking (`16 ms` reverse + `20 ms` stop) only when `lineVisible && (mask & CENTER_MASK) && abs(position - 3500) <= 850`.
   - Phase 3 spins purely in place (pulsed `8 ms` jog / `12 ms` coast within `1200` of center) until `lineVisible && (runs == 1) && (mask & CENTER_MASK) && abs(position - 3500) <= 300`, and holds `stopMotors()` for `20` consecutive ticks (`40 ms`) so yaw inertia and `filteredPosition` settle completely before `resumeFollow()` drives ahead.
4. **Eliminated Back-to-Back Double Pivots & `UTURN` Exit Overshoot:**
   - Raised `JUNC_COOLDOWN_MS` from `280` to `380 ms` and tightened the QTR-only `branchCandidate` guard from `< 1400` to `< 900` (keeping the outboard-IR clause `< 1600` active).
   - Tightened `ST_UTURN` Phase 2 capture to `lineVisible && (mask & CENTER_MASK) && abs(position - 3500) <= 650` (`6` ticks, `180 ms` window).
5. **Protected `ST_ANGLE_SCAN` Against Unidirectional `encR`:**
   - Uses dual-encoder differential `(dL - dR) / 2` only when `dL` and `dR` oppose as expected during spin, otherwise falling back to `dL` (`encL`, verified directional) so CCW sweeps never cancel to `0°`.
6. **Preserved Calibration Span & Obstacle Pause:**
   - Kept `MIN_CAL_SPAN = 100`, `OBSTACLE_PAUSE_MS = 400`, all pin definitions, `$POS`/`$DAT`/`$CODE`/`[ACTION]`/`[SYNC]` formats, and 24-param `$CFG` ordering unchanged.

---

### 3. Complete Updated Firmware (`1.15.6.3.ino`)
