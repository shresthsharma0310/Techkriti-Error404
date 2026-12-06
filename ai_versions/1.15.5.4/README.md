# Firmware 1.15.5.4

Upgraded from `1.15.5.3` (via Web Chat).

**Compile Status:** PASSED for arduino:avr:mega

## Notes & Changes
### Root Causes Found

1. **Broken `ST_PIVOT` Capture Logic (`REACQUIRE_CONFIRM = 16` while spinning without braking)** (`Code-1.15.5.1.ino` lines 249, 2142â€“2157; `session_data.json` seq 78â€“99; `quad_4panel.mp4` 00:05):
   - At `12.258s`, `ST_PIVOT` spun right at `pivotSpeed = 160` and crossed the target line cleanly at `12.330s` (`$POS,3615,1`).
   - Entering `pivotPhase == 2` continued calling `spin(pivotDir, pivotCaptureSpeed)` (`120` PWM) with **no active brake and no motor stop**, requiring `REACQUIRE_CONFIRM = 16` consecutive ticks (`32 ms`) inside `REACQUIRE_WINDOW` (`3500 Â± 800`). At ~34 position units/ms, the robot rotated completely past the window (`3615 -> 326 -> 13`) before reaching 16 ticks, then spun blindly for ~330Â° (`12.934s`) and timed out into `ST_LOST` at `13.636s`.
   - `pivotPhase == 2` also lacked closed-loop centering/overshoot recovery (`lineVisible` outside center or brief loss after braking).

2. **Stale `filteredPosition` EMA Blending on Line Reacquisition** (`Code-1.15.5.1.ino` lines 854â€“878; `session_data.json` seq 88â€“91):
   - In `readQTRLine()`, when `lineVisible` transitioned from `false` to `true`, `filteredPosition` was not snapped to `rawPos` and instead blended `0.68 * rawPos + 0.32 * staleFilteredPosition`.
   - At `12.934s`, after spinning from `pos = 13` (`vis = 0`) to seeing the line on the far right (`seq 89: pos = 6158, vis = 1`), the EMA filter synthesized an intermediate position inside `REACQUIRE_WINDOW`, falsely tripping `pivotPhase = 2` (PWM dropped `160 -> 120` in `seq 91`) and blowing past the line a second time (`seq 90: pos = 146, vis = 0`).

3. **`ST_LOST` Recovery Stall & Infinite `LP_CAPTURE <-> LP_SEARCH1` Loop** (`Code-1.15.5.1.ino` lines 130, 1466â€“1535; `session_data.json` seq 99â€“123):
   - `LOST_CAPTURE_PWM = 90` barely overcame static friction after `LP_BRAKE` stopped the motors (`seq 104â€“110` moved only `47â€“62` encoder ticks per ~200 ms vs `117â€“130` ticks at `160` PWM).
   - When `LP_CAPTURE` timed out at `450 ms` (`14.351s`, while `pos = 7000, vis = 1`), it unconditionally jumped back to `LP_SEARCH1`, which immediately saw `lineVisible == true` and re-entered `LP_BRAKE -> LP_CAPTURE` instead of advancing to `LP_SEARCH2` / `LP_UTURN`.
   - `LP_GAP_PROBE` also had a dead zone between `65` and `72` encoder ticks where neither `isLineReacquired()` nor the `elapsed > 350` timeout branch executed (`Code-1.15.5.1.ino` lines 1434, 1449).

4. **Non-Atomic 32-bit `usEchoStartMicros` Pre-Check in `updateUltrasonic()`** (`Code-1.15.5.1.ino` line 619):
   - `if (usEchoStartMicros > 0)` read a 4-byte ISR-updated `volatile uint32_t` outside `noInterrupts()` on 8-bit AVR before the atomic read inside the block.

---

### Complete Fixed `.ino` Sketch
