# Firmware 1.15.6.1

Upgraded from `1.15.6.0` (via Web Chat).

**Compile Status:** PASSED for arduino:avr:mega

## Notes & Changes
Analyzed 1.15.5.5.ino:L1-800
Analyzed config.json:L1-26
Analyzed run_meta.json:L1-8
Analyzed 1.15.5.5.ino:L801-1600
Analyzed 1.15.5.5.ino:L1601-2400
Analyzed 1.15.5.5.ino:L2401-2575
Analyzed session_data.json:L1
Analyzed media_1796912135214_b7e5338b.mp4
Analyzed media_1796912135216_2c53bca3.mp4
Analyzed session_data.json:L1
Analyzed session_data.json:L1

### 1. Frame-by-Frame Video & Telemetry Correlation (Test #1)

Correlating `camera_feed.mp4`, `telemetry_data.mp4`, [session_data.json](file:///c:/Users/LENOVO/Downloads/test/session_data.json), [config.json](file:///c:/Users/LENOVO/Downloads/test/config.json), and [1.15.5.5.ino](file:///c:/Users/LENOVO/Downloads/test/1.15.5.5.ino):

| Timestamp (`mm:ss.s`) | Visual & Telemetry Observation | Root Cause in [1.15.5.5.ino](file:///c:/Users/LENOVO/Downloads/test/1.15.5.5.ino) |
| :--- | :--- | :--- |
| **00:06.8–00:07.0** | QTR calibration report shows spans `153–208` (`min` `778–852`, `max` `986–1010`), triggering `[CAL_WARN] Narrow span (<300) mask=0xFF!`. Auto-thresholds set to `ACTIVE_THR=516`, `STRONG_THR=766`, `MIN_LINE=420`. | `MIN_CAL_SPAN = 100` (L266) lets `checkCalibration()` pass narrow-span runs without retrying, forcing high line thresholds. |
| **00:09.25–00:09.34** | False `FOLLOW -> JPROBE` on the initial curve (`pos=2582`, `err=959`, `irL=0, irR=0`), recovering `JPROBE -> FOLLOW` with `err=-1729, corr=-117`. | The QTR-only clause of `branchCandidate` (L1934) lacks a centering check (`abs(position - 3500) < 1400`). |
| **00:11.31–00:13.51** | Entering the left curve (`err=-374, corr=-30`), robot falsely triggers `FOLLOW -> DECODE`, emits `$CODE,0011` (`t=11.39s`), loses line (`vis=0, pos=2042`), enters `LOST` for `1.72s`, and overshoots upon recovery to `pos=6643` (`err=3037, corr=240`). | `bothSidesWide` (L1883–1884) is not gated by `entryAligned`; `entryAligned` (L1888) only checks `centeredFollowCount >= 3` (6 ms); `LP_BRAKE` (12 ms) & `LP_CAPTURE` (`<1800`) exit before rotation settles. |
| **00:16.26–00:16.37** | False `FOLLOW -> JPROBE` on curve (`pos=2509`, `err=-1144`, `corr=-87`, `irL=0, irR=0`), returning to `FOLLOW` at `pos=1520`. | Unchecked QTR-only `branchCandidate` (L1934) trips on angled curve entry. |
| **00:16.99–00:19.81** | False `FOLLOW -> DECODE` on curve (`err=-266`), emits `$CODE,1010` (`t=17.17s`), hits `vis=0` (`pos=2573`), enters `LOST` twice (`17.40s–17.65s` and `18.08s–19.50s`), overshoots to `pos=6759` (`corr=240`), and bounces back into `LOST` at `19.80s`. | Missing `entryAligned` gate on `bothSidesWide`, `centeredFollowCount >= 3` too short, and `LP_BRAKE`/`LP_CAPTURE` recovery overshoot. |
| **00:20.71–00:22.97** | After completing a legitimate 90° pivot (`PIVOT -> FOLLOW` at `21.30s`), a **second back-to-back `JPROBE -> JALIGN -> PIVOT`** fires **186 ms later** (`21.48s`, `pos=4641, err=1042`). During the second pivot, `PWM=115` creeps with `vis=0` (`22.09s–22.90s`) and exits to `pos=6492` (`corr=240`). | `JUNC_COOLDOWN_MS = 160` (L287) expires while still straightening out; `branchCandidate` lacks centering guard; `LOST_CAPTURE_PWM = 115` (L130) is near stall. |
| **00:24.00–00:29.72** | `vis=0` dropout while centered (`pos=3675`, `err=175`) triggers `LOST`, followed by blind exit (`pos=4905, vis=0` at `25.51s`), immediate re-entry into `LOST` (`25.74s–29.29s`), and edge overshoot (`pos=6691`). | Narrow calibration span (`MIN_LINE=420`) causes center dropouts; `LP_BRAKE` (12 ms) and `LP_CAPTURE` (`<1800`) exit prematurely. |
| **00:36.77–00:39.35** | False curve `JPROBE` (`36.77s`), then legitimate `PIVOT` (`37.23s`) **stalls in Phase 3 for >1.0s** at `PWM=115` (`encL=5245..5253`, `encR=6021..6027` frozen, `vis=0` flickering) until the `1400 ms` timeout forces `PIVOT -> LOST` (`38.49s`). | `LOST_CAPTURE_PWM = 115` stalls under micro-turn static friction, and `ST_PIVOT` Phase 3 (L2509–2514) requires 3 consecutive ticks of `<=800` (`isLineCentered()`), resetting on any `vis=0` flicker. |
| **00:39.35–00:50.29** | Repeated `vis=0` dropouts (`39.35s` `pos=3154`, `40.33s` `pos=3967`, `45.86s` `pos=3896`, `48.07s` `pos=4054` while `us=20 cm`), causing multi-second `LOST` recoveries and overshoots (`pos=6635`). | Narrow calibration thresholds (`MIN_CAL_SPAN=100`), weak `LP_BRAKE`, and loose `LP_CAPTURE`. |

---

### 2. Root Causes & Applied Fixes

1. **Issue 1 — Narrow QTR Calibration Span:** Raised `MIN_CAL_SPAN` from `100` to `200` (within the `<=220` safeguard) while keeping `MIN_LINE_CONTRAST = 250` intact.
2. **Issue 2 — False `DECODE` Triggers on Curves:** Moved `entryAligned` above `bothSidesWide`, gated `bothSidesWide` with `entryAligned`, raised `centeredFollowCount >= 3` to `>= 25` (50 ms at 500 Hz), and added `updateJunctionIrLatch()` + IR abort to `startJunction()` in `ST_DECODE_CODE` `decodePhase == 1` before `emitDecodedCode()`.
3. **Issue 3 — Curve `JPROBE` Chatter & Double Pivots:** Increased `JUNC_COOLDOWN_MS` from `160` to `280` ms and added `&& abs(position - 3500) < 1400` to the QTR-only clause of `branchCandidate` while preserving the outboard-IR clause.
4. **Issue 4 — `UTURN` Early Cutoff / Blind Exit & `LOST` Obstacles:** Raised `TICKS_UTURN_MAX` from `260` to `360` and `basePivotCaptureSpeed` from `120` to `140`; changed `ST_UTURN` Phase 2 `120 ms` fallback to `resumeFollow()` only if `lineVisible` (else `startLost()`); expanded the ultrasonic obstacle check in `loop()` to `ST_FOLLOW || (ST_LOST && lostPhase == LP_GAP_PROBE)`.
5. **Issue 5 — `PIVOT` Phase 3 Stall & `LOST` Overshoot:** Raised `LOST_CAPTURE_PWM` from `115` to `132`; relaxed `ST_PIVOT` Phase 3 exit to `lineVisible && abs(position - 3500) <= 1000` with `pivotCaptureCount >= 2`; increased `LP_BRAKE` active reverse pulse to `22 ms` (`36 ms` total settle) and tightened `LP_BRAKE` / `LP_CAPTURE` exits to `lineVisible && abs(position - 3500) <= 1000`.
6. **Feature 1 — First-Code Pacing (`X * 2` s) & `0000` Loop:** Added `MissionStage` (`MS_WAIT_FIRST_CODE -> MS_PACE_TO_ZERO -> MS_WAIT_NODE_C -> MS_NODE_C_JUNCTION -> MS_NORMAL`) and `PacePhase` (`PACE_UTURN_OUT`, `PACE_DRIVE_BACK`, `PACE_UTURN_RETURN`), suppressing code decoding while `paceLoopActive == true` and preserving obstacle U-turn priority without resetting `speedGateStartMs`.
7. **Feature 2 — Node C Angle-Targeted Junction (`Y * 15°`):** Added `TICKS_PER_DEGREE = (float)TICKS_UTURN_MAX / 180.0f` (`2.0` ticks/deg) and single-shot `ST_ANGLE_SCAN` triggered from `evaluateJunction()` when `missionStage == MS_NODE_C_JUNCTION`, sweeping CW then CCW up to `min(nodeCTargetAngleDeg + 20, 180)` with ±15° capture, closest-lane fallback, `2500 ms` timeout, and `[ACTION]` logging.

---

### 3. Complete Updated Firmware (`V1.16.3` / Updated `1.15.5.5.ino`)
