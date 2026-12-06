# Firmware 1.15.5.2

Upgraded from `1.15.5.1` (via Web Chat).

**Compile Status:** PASSED for arduino:avr:mega

## Notes & Changes
### Root Causes Identified

1. **False Junction Trigger on Smooth Curve (`t=13.2s`) & `ST_PIVOT` Overshoot (`13.2s–14.8s`)**:
   - In `processFollowState()`, `branchCandidate` (`(leftBranch || rightBranch) && centerTrack && activeCount >= 4`) fired on a curved bend where the 2 cm tape diagonally spanned 4 sensors (`S3..S6`), causing the robot to abandon PID, drive straight off the curve during `ST_JUNC_PROBE`/`ST_JUNC_ALIGN`, and spin >500° in `ST_PIVOT`.
   - In `ST_PIVOT`, Phase 2 kept spinning at `pivotCaptureSpeed` (`120` PWM) without braking and required `REACQUIRE_CONFIRM` (`16` ticks = `32 ms`) of centered line detection while moving—causing it to spin straight past the line (`$POS,2819,1` → `$POS,167,0`) until `PIVOT_TIMEOUT_MS` timed out to `ST_LOST`.

2. **Premature `LP_GAP_PROBE` Entry & Unbounded `LP_UTURN` Spin (`t=16.1s`, `t=19.1s–21.7s`)**:
   - `startLost()` entered `LP_GAP_PROBE` whenever `abs(lastPosition - 3500) < 800` (with only a `15 ms` debounce in `processFollowState()`), even during active sharp turns (`err=-531`, `pwmL=7, pwmR=201` at `19.06s`), driving straight off the track for up to `350 ms` / `72` ticks before starting search.
   - `LP_UTURN` used `UTURN_TIMEOUT_MS` (`3500 ms`), causing the robot to spin over two full 360° revolutions (`encL: 326 -> -538`, `encR: 239 -> 1242`) on empty floor at the end of the run instead of bounding recovery spin and stopping.
   - `startLost()` fell back to `uturnDir` for `lastPosition` in `[2800..4200]` instead of steering toward the side of `lastPosition - 3500`, and resetting encoders in `LP_GAP_PROBE`/`ST_DECODE_CODE`/`ST_UTURN` broke continuous odometry.

3. **False `$CODE,1010` on Line Gap (`t=10.3s–10.4s`)**:
   - Crossing a normal gap while slightly left-shifted (`$POS,1801,1`) triggered `readBitLeft()` via single sensor `S2` during both Row 1 and Row 2 of `LP_GAP_PROBE`, emitting `$CODE,1010`. `LP_GAP_PROBE` is strictly for Row-1-white (`C=0, D=0`) blocks and did not exit early when a narrow centered line reappeared, nor did `readBitLeft()`/`readBitRight()` require ≥2 active sensors per 3 cm half-cell.

4. **PID Derivative Noise Spikes, Motor Stall Deadband, & Reacquire Lag**:
   - With `config.json` curve base speeds (`90/80/70/65`) and `MIN_EFFECTIVE_PWM = 85`, `followPID()` frequently commanded `PWM = 7..51` forward and `-13..-45` reverse, stalling the inner motor in its static-friction deadband.
   - Narrow QTR calibration span (`139..147`) combined with `POSITION_ALPHA = 0.68`, `dFilterAlpha = 0.50`, `effectiveKd = 0.90`, `errorDeadband` applied before derivative differencing, and stale `filteredPosition` lag on `lineVisible` recovery produced `dTerm` spikes up to `+54.83` / `-147.54` / `-61.18`.

5. **`Serial3` TX Buffer Overruns Dropping Calibration Rows (`S0–S2`) & Truncating Packets (`19.104s`)**:
   - `printCalibrationReport()` sent the table header and `S0–S7` rows faster than the 64-byte `Serial3` TX buffer / ESP bridge could drain, dropping `S0–S2` and truncating `----`.
   - `[ACTION]` and `$DAT` sent in the same 2 ms loop tick collided on `Serial3` (producing `"5,807,0,0,0,0,LOST"` at `19.104s`), and `pidPTerm`/`pidDTerm` were not cleared immediately upon state transition.
