# Firmware 1.15.6.6

Upgraded from `1.15.6.5` (via Antigravity).

**Compile Status:** PASSED for arduino:avr:mega

## Notes & Changes
### Root Causes Diagnosed

1. **Severe Axle-to-IR Lever-Arm Mismatch on 90° Turns & Junctions (`axle to ir sensor = 19 cm`)**
   - `TICKS_JUNC_PROBE_DIST` was hardcoded to `26` ticks (~2.4 cm) with `PROBE_MS = 130` ms and an early exit at `!lineVisible && jDist >= 16` (~1.5 cm), followed by `ST_JUNC_ALIGN` reversing back toward ~2.2 cm.
   - Because the QTR sensor bar sits **19 cm ahead of the drive axle**, the robot aborted `ST_JUNC_PROBE` and pivoted in place while the axle was still **~16–17 cm behind the corner** (visible at `11.6s`, `15.9s`, and `18.7s` in the video). Spinning around an axle 16 cm short of the corner swung the 19 cm sensor boom wide, caused violent multi-bounce overshoots in `ST_PIVOT`, and dumped the robot into `ST_LOST` (`17.1s`, `20.2s`).
   - Also, `TICKS_*` constants assumed `10 ticks/cm`, whereas the telemetry shows **`~11.0 ticks/cm`** linearly (`537` ticks over ~49 cm) and **`~1.76 ticks/deg`** rotationally (`~316` ticks per 180° for the `17.6 cm` wheel-center track width from `19.3 cm - 1.7 cm`).

2. **Open-Loop Spin Asymmetry & Single-Channel/Inverted Right Encoder Behavior**
   - `session_data.json` shows `encR` (`encRightInvert = 1`) **monotonically decreases regardless of `dirR` (`FWD` or `REV`)**, while open-loop `spin()` suffered ~2:1 wheel-travel mismatch (`|dL| = 216` vs `|dR| = 474` during `PACE_OUT` U-turn at `23.4s–24.5s`, and `70` vs `180` during pivots) due to motor/caster drag (`13.5 cm` rear caster). This shifted the robot's pivot center sideways by ~8–10 cm so `PACE_OUT` missed the line completely at 180°.
   - In `ST_ANGLE_SCAN`, combining `dL + dR` with a unidirectional `encR` would cancel `dL` during CW sweeps.

3. **Unintended `LP_GAP_PROBE` Straight-Line Excursions from `ST_LOST`**
   - When `ST_UTURN` (`24.9s`) or post-pivot `ST_FOLLOW` (`17.1s`, `21.3s`) entered `startLost()`, `pidOutputOut` was `0` (or low) and stale `lastPosition` was within `3500 ± 850`, causing `startLost()` to select `LP_GAP_PROBE` and drive **~8 cm straight forward off the track** before starting rotational search.

4. **False `ST_DECODE_CODE` Entry on 90° Right Turn (`13.4s`)**
   - `isRightHalfWideTrigger()` (`S4..S6`) did not guard against `S7` (`farRightEdge`) or abort fast enough before `ST_DECODE_CODE` drove ~7 cm forward (`13.4s–13.5s`), and the subsequent `startJunction()` did not subtract the distance already traveled.

5. **19 cm Boom Overshoot in `ST_PIVOT`, `PACE_DRIVE_BACK` Timer Leak, Derivative Kick & `$CFG` Echo Drops**
   - At 19 cm radius, the QTR array moves at `2.16×` wheel tangential speed, causing `ST_PIVOT` to overshoot `3500` repeatedly before settling.
   - `paceDriveBackStartMs` used wall-clock `millis()`, so `828 ms` spent spinning in `ST_LOST` (`25.3s–26.1s`) consumed the `699 ms` `PACE_DRIVE_BACK` timer and triggered `PACE_RETURN` immediately upon touching the line.
   - Brief `!lineVisible` dropouts inside `ST_FOLLOW`'s debounce window caused a `dTerm` spike (`120.0`) on recovery when `lastRawError` was not re-latched.
   - Unchunked `Serial3.println(line)` in `waitForConfigValues()` overflowed the 64-byte UART/ESP echo buffer on `[CFG] Received:`.

---
