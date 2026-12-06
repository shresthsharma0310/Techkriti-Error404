# Firmware 1.15.5.2

Upgraded from `1.15.5.1` (via Web Chat).

**Compile Status:** PASSED for arduino:avr:mega

## Notes & Changes
### Root Causes Identified in `Code-1.15.5.1.ino` & `config.json`

1. **White-on-Black (`isWhiteLine`) Sensor Analysis Bug (`analyzeSensors()`):** `qtr.readLineWhite(sensorValues)` leaves `sensorValues[]` un-inverted (`0` = white, `1000` = black), but `analyzeSensors()` evaluates `sensorValues[idx] >= ACTIVE_THR` without inverting (`1000 - val`) when `isWhiteLine == true`, causing the black background to look like wide active line branches/checkers.
2. **Motor Stall Below `MIN_EFFECTIVE_PWM` (`followPID()` & `config.json`):** `config.json` configures `speedGentle=90`, `speedMedium=80`, `speedSharp=70`, and `speedMinBase=65` (below `MIN_EFFECTIVE_PWM = 85`), while `speedMinBase` is unused in `followPID()`. On medium/sharp curves with small PID correction, both wheels can drop below `85` PWM and stall.
3. **Unvalidated & Integer-Only `$CFG` Parsing (`waitForConfigValues()`):** Any stray `Serial3` line (e.g., ESP status output) containing commas is accepted as a valid config with zeroed PID gains because there is no `else` rejection when `$CFG,` / `CFG,` / `$CONFIG,` / `CONFIG,` is missing. Additionally, `Kp/Ki/Kd/speedScale` use `toInt() / 10000.0f`, which zeroes out unscaled float strings.
4. **Premature `setupService()` Before Pin/ISR/Serial3 Setup (`setup()`):** `Serial3.begin(115200)` is gated inside `#if DEBUG_SERIAL`, and `setupService()` (`updateUltrasonic()`, `updateBackground()`) runs during the ESP wait and `$CFG` wait loops before `US_TRIG`, `US_ECHO` ISR, `IR_*`, motor pins, `STBY`, and `stopMotors()` are configured.
5. **Non-Atomic 32-Bit `usEchoStartMicros` Read (`updateUltrasonic()`):** On ATmega2560 (8-bit AVR), reading the 4-byte `volatile uint32_t usEchoStartMicros` outside `noInterrupts()` risks torn reads against `usEchoISR()`.
6. **`LP_GAP_PROBE` Dead Zone, Stall Lockup, and Missing Pre-Debounce Offset (`startLost()` / `runLost()`):** `else if (cDist >= 72 || elapsed > 350)` is nested after `else if (cDist < 65)`, leaving `cDist` `65..71` unhandled and preventing the `elapsed` timeout from firing if the robot stalls (`cDist < 65`). Also, `decodeTickOffset` is reset to `0` despite ~15 ms (~5 ticks) of pre-debounce travel into Row 1.
7. **2x2 Decoder Exit Guard (`ST_DECODE_CODE` Phase 2):** Phase 2 can exit onto a wide `11` Row 2 if encoders over-count, and waits an extra 8 ticks past `TICKS_BLOCK_6CM` before resuming PID; requiring `activeCount <= 4` allows clean exit right at the outgoing line (`TICKS_BLOCK_6CM + 3`).
8. **Blind `resumeFollow()` After `ST_UTURN` Timeout:** When `spinTicks >= TICKS_UTURN_MAX` triggers without `lineVisible`, Phase 2 waits 120 ms and unconditionally calls `resumeFollow()` off-line instead of handing off to `startLost()`.
9. **`ST_PIVOT` Phase 2 Overshoot:** Phase 2 continues spinning at `pivotCaptureSpeed` (`120` PWM) for 16 ticks (32 ms) even after `isLineCentered()` is true, causing rotational overshoot past the target line.
10. **Stale `static` Debounce Timers (`lostSince`, `checkerLostSince`):** Local `static` timers in `processFollowState()` and `ST_CHECKER` are not cleared when `startUturn()` or state transitions interrupt them, causing false immediate `ST_LOST` triggers upon returning to `ST_FOLLOW`.
