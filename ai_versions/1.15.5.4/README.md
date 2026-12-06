# Firmware 1.15.5.4

Upgraded from `1.15.5.3` (via Antigravity).

**Compile Status:** PASSED for arduino:avr:mega

## Notes & Changes
### Root Causes Found

1. **False `ST_DECODE_CODE` triggers on curves & off-center lines (`oneSideWide` + `readBitLeft()`/`readBitRight()`)**:
   - In [`1.15.5.3.ino`](file:///C:/Users/LENOVO/Documents/Techkriti%20IARC/Python%20server/Code-1.15.5.6/antigravity_runs/agy_b75c520d/1.15.5.3.ino), `readBitLeft()`/`readBitRight()` used a lowered threshold (`ACTIVE_THR - 60`) and only required 2 hits in `{S0,S1,S2}` or `{S5,S6,S7}`, while `oneSideWide` triggered on `activeCount >= 3` within 120 ms of being centered without checking PID steering effort (`pidOutputOut`) or lateral offset.
   - As seen in [`session_data.json`](file:///C:/Users/LENOVO/Documents/Techkriti%20IARC/Python%20server/Code-1.15.5.6/antigravity_runs/agy_b75c520d/session_data.json) and [`cam_and_telemetry.mp4`](file:///C:/Users/LENOVO/Documents/Techkriti%20IARC/Python%20server/Code-1.15.5.6/antigravity_runs/agy_b75c520d/cam_and_telemetry.mp4), normal 2 cm curves/drifts triggered 14 bogus `DECODE` entries (`0101`, `0001`, `1010`, `0010`, `0110`, `1110`), driving straight off the curve into `ST_LOST`.
   - Additionally, letting `followPID()` run during the `codeCandActive` confirmation ticks twisted the robot sideways before `ST_DECODE_CODE` locked straight.

2. **Real 2x2 code block hijacked by `ST_JUNC_PROBE` and mis-sampled (`S3`/`S4` excluded + `IR` abort)**:
   - At `30.85s` in [`session_data.json`](file:///C:/Users/LENOVO/Documents/Techkriti%20IARC/Python%20server/Code-1.15.5.6/antigravity_runs/agy_b75c520d/session_data.json), `JUNCTION_CONFIRM = 5` ticks (~10 ms) preempted `TICKS_CODE_CONFIRM = 9` ticks and sent the code feature into `JPROBE` (`irL=1, err=-1083`) -> `FOLLOW` -> `LOST`.
   - `ST_DECODE_CODE` Phase 0 also aborted valid `10xx`/`01xx` blocks to `startJunction()` whenever one outboard IR grazed the 6 cm block edge (`irLeftLatched && !readBitRight()` or `irRightLatched && !readBitLeft()`).
   - `readBitLeft()`/`readBitRight()` excluded `S3` and `S4`, causing a 3 cm half-block shifted by even ~5–8 mm to undercount hits during decoding.

3. **`LP_GAP_PROBE` shadowed timeout & Row 2 early-exit / tick-window issues (for `00xx` blocks)**:
   - In `runLost()`, `else if (cDist >= (TICKS_BLOCK_6CM + 24) || elapsed > 350)` was shadowed by the preceding `else if (cDist < (TICKS_BLOCK_6CM + 24))`, making the `elapsed > 350` timeout unreachable whenever encoders lagged.
   - `TICKS_ROW2_END = 57` / `TICKS_BLOCK_6CM = 66` ran slightly long relative to the robot's ~9.3–10 ticks/cm travel (`57` ticks can overlap the 6 cm exit line), and `ST_DECODE_CODE` Phase 2 resumed `ST_FOLLOW` even when `!lineVisible`.

4. **In-place spin capture stall in `ST_LOST` (`LP_CAPTURE`) and `ST_PIVOT` Phase 3**:
   - `LOST_CAPTURE_PWM = 90` and `MIN_EFFECTIVE_PWM = 85` in zero-radius `spin()` stalled on floor tire scrub (`11.64s–11.82s`, `31.51s–34.47s`, `39.31s–39.74s` encoder deltas of only a few ticks), trapping the robot in `ST_LOST` (`81` samples; `LOST` phase timer resets prevented `LOST_UTURN_TIMEOUT_MS` from ever stopping the loop).

5. **`$CFG` `Serial3` RX/TX 64-byte buffer drops**:
   - In [`session_data.json`](file:///C:/Users/LENOVO/Documents/Techkriti%20IARC/Python%20server/Code-1.15.5.6/antigravity_runs/agy_b75c520d/session_data.json) lines 6–7, the 80-byte `$CFG` echo dropped `,190,90,80,70,65,` (`$CFG,680,8,18,10000130,...`) due to unpaced `Serial3` prints exceeding the 64-byte hardware buffer, and `delay(5)` in `waitForConfigValues()` risked overflowing the 64-byte RX buffer.
