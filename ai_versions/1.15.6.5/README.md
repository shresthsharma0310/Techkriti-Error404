# Firmware 1.15.6.5

Upgraded from `1.15.6.4` (via Antigravity).

**Compile Status:** PASSED for arduino:avr:mega

## Notes & Changes
### Root Causes Identified

1. **180° U-Turns at 90° Corners (`ST_JUNC_PROBE` / `ST_JUNC_ALIGN` / `ST_PIVOT`)**
   - **Blind `pivotPhase == 0` too long (`spinTicks >= 55 || elapsed >= 220`):** In Turns #3 (`20.09s`), #4 (`22.80s`), and #5 (`27.30s`), the robot swept completely across the 90° exit line (`pos=6169 -> 2012 -> 73` and `pos=212 -> 3607 -> 6967`) while still locked in blind `pivotPhase == 0`, then entered `pivotPhase == 1` with no line visible and kept spinning to 180° onto the incoming line.
   - **Excessive `ST_JUNC_ALIGN` reverse (`jprobeTravel + 4`, `16..32` ticks) + short `PROBE_MS` (`85 ms`):** `PROBE_MS = 85` cut `JPROBE` short before `TICKS_JUNC_PROBE_DIST` (`28`), and `JALIGN` then reversed 16–32 ticks behind the corner, pulling the wheel axle backward so the front-mounted QTR bar swung short of or barely grazed the 90° exit line.
   - **No 90° overshoot guard in `pivotPhase == 1` & weak brake in `pivotPhase == 2`:** When `pendingTurn` is `T_LEFT` or `T_RIGHT`, `pivotPhase == 1` had no max-angle reversal guard (so any miss continued to 180°), and `pivotPhase == 2`'s `16 ms` brake caused large overshoots (`5983 -> 1977`, `528 -> 5722`) and long Phase-3 oscillations.

2. **`ST_UTURN` Overshoot Dumping into `ST_LOST` (`18.89s`, `35.84s`)**
   - `uturnPhase == 1` stopped motors without an active reverse-brake pulse when detecting the line, allowing inertia to carry the sensors past the line (`pos=6827, vis=0`). `uturnPhase == 2` only held `stopMotors()` with no re-center recovery, timing out after `180 ms` into `ST_LOST`.

3. **Curve Weaving, Bang-Bang Motor Snaps, and PID Integral Windup (`followPID`)**
   - **Deadband breaks zero-crossing reset:** Clamping `error` to `0.0f` inside `±25` caused `lastError` to become `0.0f`, preventing `(error > 0 && lastError < 0)` from resetting `integral` across center crossings (`iTerm` stayed opposite-sign to `err`).
   - **Motor deadband step discontinuity:** Dropping from `DRIVE_FLOOR_PWM = 60` to `0` (brake) and snapping directly from `-18` to `-85` PWM (`-MIN_EFFECTIVE_PWM`) caused harsh curve jerks and oscillations (`err` swinging `+1176 -> -1357`).
   - **Double-filter lag:** Low `POSITION_ALPHA` (`0.55`) plus `dFilterAlpha` (`0.25`) delayed `dTerm` on S-curve reversals.

4. **Small Telemetry / State Irregularities**
   - **Brief false `FOLLOW -> LOST` on continuous line (`10.44s`):** Centered `LOST` debounce of `18 ms` triggered on a brief tile-glare dip.
   - **Premature exit from `LP_GAP_PROBE` on Row-2 half-blocks (`33.78s`, `1000`):** `isLineReacquired()` matched the wide left half-block (`STRAIGHT_MASK`) before reaching the centered exit line, resuming `FOLLOW` with `err = -2586`.
   - **Encoder polarity handling in `ST_ANGLE_SCAN`:** With `encRightInvert = 1` (`config.json`), `dL` and `dR` share the same sign during an in-place spin (`dL * dR > 0`), bypassing dual-encoder averaging.

---
