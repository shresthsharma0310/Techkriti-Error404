# Firmware 1.15.5.7

Upgraded from `1.15.5.6` (via Web Chat).

**Compile Status:** PASSED for arduino:avr:mega

## Notes & Changes
I couldn't see any video or frames in this message, and the telemetry summary for Test #6 is empty (1 event, 0 `[DAT]` samples). So I couldn't check anything against timestamps. The fixes below come from your 3-test report plus a read-through of the code. I haven't compiled this or run it on the robot, so please compile it and test it on hardware.

**Fixes from the report**
1. **Calibration span:** `MIN_CAL_SPAN` 100 → 200, so narrow spans now retry. `MIN_LINE_CONTRAST` is untouched. The calibration sweep now uses a fixed `CAL_SPEED = 115`, so raising `LOST_CAPTURE_PWM` doesn't change its sweep timing.
2. **False DECODE:**
   - `bothSidesWide` is now gated by `entryAligned`, which needs `centeredFollowCount >= 25`.
   - The outboard-IR latch check and abort-to-`startJunction()` now run in DECODE phases 0 and 1, before the code is emitted.
3. **Curve JPROBE and double pivots:**
   - `JUNC_COOLDOWN_MS` is now 280.
   - The QTR-only `branchCandidate` clause now requires `abs(position-3500) < 1400`.
   - The outboard-IR clause is unchanged.
4. **UTURN and obstacles:**
   - `TICKS_UTURN_MAX` is now 360 and `basePivotCaptureSpeed` is 140.
   - After the 120 ms settle, UTURN phase 2 resumes FOLLOW only if the line is visible. Otherwise it calls `startLost(true)`, which goes straight to rotational search so it doesn't drive straight blind.
   - The obstacle check now also runs in `ST_LOST` during `LP_GAP_PROBE`.
5. **PIVOT and LOST overshoot:**
   - `LOST_CAPTURE_PWM` is now 132.
   - PIVOT phase 3 exits on `lineVisible && |pos-3500| <= 1000` with 2 consecutive ticks. It also tolerates up to 3 blank ticks before reversing.
   - The `LP_BRAKE` reverse pulse is now 22 ms, with 36 ms total including the settle.
   - `LP_BRAKE` and `LP_CAPTURE` only resume FOLLOW when `lineVisible && |pos-3500| <= 1000`. I applied the tighter window to `LP_BRAKE` as well because it had the same early exit.

**Extra bug found by reading the code**
- `startLost()` called `transitionToState(ST_LOST)` first, which zeroes `pidOutputOut`. The "not mid-turn" check `abs(pidOutputOut) < 90` was therefore always true. It now captures the correction before the transition.

**Mission features**
- **Mission state machine:** `MissionStage` is initialised in `setup()`. `missionHandleCode()` is called from both code-emit sites and logs `[ACTION] MISSION: …`.
- **Pacing loop:**
  - It runs `PACE_OUT` U-turn → timed drive-back → `PACE_RETURN` U-turn.
  - `speedGateStartMs` is never cleared.
  - An obstacle U-turn during the drive-back ends the pace loop, since it already turns the bot back toward `0000`.
  - Only a `0000` from `LP_GAP_PROBE` counts as the pacing target.
  - While pacing, code blocks are still driven through (DECODE and GAP_PROBE run as normal). Only `$CODE` emission and mission handling are suppressed. Suppressing detection outright would make a code block look like a junction and trigger a pivot.
- **Angle scan:**
  - `ST_ANGLE_SCAN` (shown as `ASCAN` in `$DAT`) fires once from `evaluateJunction()`. `missionStage` becomes `MS_NORMAL` on entry.
  - It sweeps CW then CCW, stops on a lane within ±15° of the target, and micro-captures.
  - If nothing matches, it returns to the closest recorded lane, or calls `startLost(true)` if there is none.
  - Targets over 180° (Y > 12) are folded to `360 - target` (225° CW is the same lane as 135° CCW), because the sweep is capped at 180° and could never match them otherwise.
