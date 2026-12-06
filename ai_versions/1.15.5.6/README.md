# Firmware 1.15.5.6

Upgraded from `1.15.5.5` (via Web Chat).

**Compile Status:** PASSED for arduino:avr:mega

## Notes & Changes
### Mistakes Found & Fixes Applied

1. **Narrow QTR Calibration Span (`vis=0` dropouts):** Raised `MIN_CAL_SPAN` from `100` to `200` (keeping `MIN_LINE_CONTRAST = 250`) so washed-out calibrations retry in `setup()`. Kept `CAL_SPEED = 115` fixed during `autoCalSweep` so raising `LOST_CAPTURE_PWM` does not alter calibration sweep timing.
2. **False `DECODE` Triggers on Curves (`0101`, `1010`, `0011`):** Gated `bothSidesWide` with `entryAligned`, raised `centeredFollowCount` from `3` to `25` (50 ms straight/centered), and extended `updateJunctionIrLatch()` + `startJunction()` abort into both `decodePhase == 0` and `decodePhase == 1` before `$CODE` emission.
3. **Curve `JPROBE` Chattering & Double Pivots:** Increased `JUNC_COOLDOWN_MS` from `160` to `280` ms and gated the QTR-only `branchCandidate` clause with `abs(position - 3500) < 1400` while preserving the outboard-IR clause.
4. **Obstacle `UTURN` Early Cutoff, Blind Exit & Missed Obstacles in `LOST`:** Increased `TICKS_UTURN_MAX` (`260` -> `360`) and `basePivotCaptureSpeed` (`120` -> `140`), expanded the loop ultrasonic check to include `state == ST_LOST && lostPhase == LP_GAP_PROBE`, and updated `ST_UTURN` Phase 2 (`finishUturn()`) to call `resumeFollow()` only if `lineVisible`, otherwise `startLost(true)` to enter rotational search directly instead of driving straight blind.
5. **Pre-Transition Correction Bug in `startLost()`:** `startLost()` previously called `transitionToState(ST_LOST)` before reading `pidOutputOut`, which zeroed `pidOutputOut` and made `abs(pidOutputOut) < 90` always true. Captured `entryCorr = pidOutputOut` before the transition.
6. **`PIVOT` Phase 3 Stall & `LOST` Overshoot:** Raised `LOST_CAPTURE_PWM` (`115` -> `132`), lengthened `LP_BRAKE` to `22 ms` active reverse (`36 ms` total), tightened `LP_BRAKE` / `LP_CAPTURE` resume condition to `lineVisible && abs(position - 3500) <= 1000`, and relaxed `ST_PIVOT` Phase 3 via `microCaptureStep()` (`<= 1000`, 2 ticks, with 3-tick blank-flicker tolerance).
7. **Mission Features (`MS_PACE_TO_ZERO` & `ST_ANGLE_SCAN`):**
   - Implemented `MS_WAIT_FIRST_CODE` -> `MS_PACE_TO_ZERO` -> `MS_WAIT_NODE_C` -> `MS_NODE_C_JUNCTION` -> `MS_NORMAL`. During `paceLoopActive`, code blocks are still driven straight through while `$CODE` emission and mission actions are suppressed (preventing code blocks from triggering `branchCandidate` pivots); obstacle U-turns preserve `speedGateStartMs`.
   - Implemented single-shot `ST_ANGLE_SCAN` (`ASCAN` in `$DAT`) with CW/CCW sweep, `>180°` target folding, a `fabs(angleDeg) >= 8.0f` guard to avoid false `0°` instant matches when `Y = 1` (`15°`), closest-lane fallback on timeout/end-of-sweep, and `microCaptureStep()` centering.
