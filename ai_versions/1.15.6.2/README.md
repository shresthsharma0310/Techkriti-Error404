# Firmware 1.15.6.2

Upgraded from `1.15.6.1` (via Web Chat).

**Compile Status:** PASSED for arduino:avr:mega

## Notes & Changes
### Mistakes Found in `1.15.6.1.ino` & Fixes Applied

*(Note: No telemetry events were recorded in the current session, so the fixes below address the exact state-machine defects in `1.15.6.1.ino` alongside your requested behaviors.)*

1. **90-Degree Turn (`ST_PIVOT`) Exits Off-Center Before Aligning to the Middle of the Line:**
   - **Cause:** In `ST_PIVOT` Phase 1, braking triggered early at `abs(position - 3500) <= 1200` (before reaching the center sensors, compounded by `filteredPosition` lag). In Phase 3, `resumeFollow()` fired after only 2 ticks (`4 ms`) with `abs(position - 3500) <= 1000` and no `CENTER_MASK` check—allowing the robot to drive straight ahead while still off-center and carrying yaw momentum.
   - **Fix:** Tightened Phase 1 brake trigger to `lineVisible && ((mask & CENTER_MASK) || abs(position - 3500) <= 750)`, extended Phase 2 settle to `30 ms` total (`14 ms` reverse + `16 ms` stop), and required Phase 3 to hold `stopMotors()` on the middle of the line (`lineVisible && (mask & CENTER_MASK) && abs(position - 3500) <= 550`) for `5` consecutive ticks (`10 ms`) before calling `resumeFollow()` to move straight ahead. Added a late-timeout (`>1100 ms`) fallback lock at `<= 900` to avoid unnecessary `ST_LOST` triggers.

2. **Obstacle Detection Immediately Spins Into U-Turn Without Stopping:**
   - **Cause:** When the ultrasonic check in `loop()` confirmed an obstacle (`<= usObstacleDistCm`), `startUturn("OBSTACLE")` immediately entered `ST_UTURN` Phase 0 and spun at `uturnSpeed` with forward momentum still active.
   - **Fix:** Added a non-blocking `OBSTACLE_PAUSE_MS` (`400 ms`) pause phase to `startUturn(const char* reason, uint16_t pauseMs = 0)` and `ST_UTURN`. When `"OBSTACLE"` triggers, the robot calls `stopMotors()` for `400 ms` (keeping the 500 Hz loop and `$POS`/`$DAT` telemetry active), re-snapshots `uturnStartL`/`uturnStartR` and `stateTimer`, and then executes the 180° U-turn. Pacing U-turns (`PACE_OUT`, `PACE_RETURN`) keep `pauseMs = 0`.

3. **Calibration Span Preserved:**
   - Kept `MIN_CAL_SPAN = 100`, `WARN_CAL_SPAN = 300`, `MIN_LINE_CONTRAST = 250`, `checkCalibration()`, and `calibrateQTR()` completely unchanged.

---

### Complete Fixed Sketch (`1.15.6.1.ino`)
