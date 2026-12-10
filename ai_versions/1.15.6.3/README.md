# Firmware 1.15.6.3

Upgraded from `1.15.6.2` (via Web Chat).

**Compile Status:** PASSED for arduino:avr:mega

## Notes & Changes
### Mistakes Found in `1.15.6.2.ino` & Fixes Applied

*(Note: No telemetry events were recorded in the current session, so the fixes below target the turn-entry, pivot-capture, and alignment defects in `1.15.6.2.ino` per your instructions.)*

1. **`ST_JUNC_ALIGN` Drove Forward Past the 90° Turn Instead of Reversing Slowly:**
   - **Cause:** After `ST_JUNC_PROBE` already drove forward `12–28` ticks past turn detection, `ST_JUNC_ALIGN` called `driveStraight(alignSpeed)` for `15 ms`, pushing the robot even further past the turn before pivoting.
   - **Fix:** Replaced `ST_JUNC_ALIGN`'s forward push with a 3-step non-blocking reverse alignment: `25 ms` `stopMotors()` to kill forward momentum, slow reverse at `JUNC_REV_PWM` (`95` PWM) for `TICKS_JUNC_REV_DIST` (`18` ticks, capped at `JUNC_REV_TIMEOUT_MS = 180 ms`), and `25 ms` `stopMotors()` settle before entering `ST_PIVOT`.

2. **`ST_PIVOT` Could Lock Early on the Corner Bar and Overshoot During In-Place Centering:**
   - **Cause:**
     - `pivotPhase == 0` exited as soon as `!(mask & CENTER_MASK)` held for `4 ms` with no minimum spin angle, risking premature lock onto the intersection corner.
     - `pivotPhase == 1` accepted `(mask & CENTER_MASK) || abs(position - 3500) <= 750`, triggering braking while `position` was still far off-center (`~1500` error when `S4/S5/S6` were covered).
     - `pivotPhase == 3` drove continuously at `132` PWM and exited after only `10 ms` (`5` ticks), before yaw inertia and `filteredPosition` lag settled.
   - **Fix:**
     - Latched `pivotStartL`/`pivotStartR` in `startPivot()` and required `calcEncoderTravel(...) >= 50` (or `elapsed >= 220 ms`) plus `centerCleared` in `pivotPhase == 0`.
     - Tightened `pivotPhase == 1` brake entry to `lineVisible && (mask & CENTER_MASK) && abs(position - 3500) <= 950` (`&&` instead of `||`), and Phase 2 active brake to `16 ms` reverse + `18 ms` stop (`34 ms` total).
     - Added pulsed in-place micro-jogging (`10 ms` spin / `10 ms` stop when within `1200` of center) in `pivotPhase == 3`, requiring `lineVisible && (mask & CENTER_MASK) && abs(position - 3500) <= 450` while stopped for `12` consecutive ticks (`24 ms`) before calling `resumeFollow()` to move ahead (`PIVOT_TIMEOUT_MS` raised to `1800 ms`).

3. **Preserved Calibration Span & Obstacle Pause:**
   - Kept `MIN_CAL_SPAN = 100`, `WARN_CAL_SPAN = 300`, `MIN_LINE_CONTRAST = 250`, and the `OBSTACLE_PAUSE_MS = 400` stop-before-U-turn behavior intact.

---

### Complete Fixed Sketch (`1.15.6.2.ino`)
