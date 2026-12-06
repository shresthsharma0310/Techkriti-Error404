# Firmware 1.15.5.5

Upgraded from `1.15.5.4` (via Antigravity).

**Compile Status:** PASSED for arduino:avr:mega

## Notes & Changes
### Root Causes Identified

1. **Wrong decode on first code (`1000` -> `1100` at 3.2s / `t=10.18s`)**:
   - `LP_GAP_PROBE` starts counting encoder ticks from `!lineVisible` (which already occurs ~0.8–1.0 cm into the Row-1 white gap due to QTR optical footprint), yet `TICKS_ROW2_START=39 .. TICKS_ROW2_END=54` sampled up to `5.4 cm` past `lostStart` — overlapping the 2 cm centered exit line (`$POS,3502,1` at `10.162s` before `$CODE,1100` at `10.177s`).
   - `decodeBitLeft()` and `decodeBitRight()` only checked `hits >= 2 && outerHits >= 1` (`S2,S3` and `S4,S5`) with `ACTIVE_THR - 40`, so the centered 2 cm exit line triggered both halves (`11`) and corrupted `1000` into `1100`.

2. **False `JPROBE` / missed left 90° turns (`4.0–4.1s` / `t=11.0s` and `19.4s` / `t=26.3s`)**:
   - `startJunction()` did not record `irL`/`irR` into `jSeenL`/`jSeenR` (and immediately called `resetJunctionIrLatch()`), and `ST_JUNC_PROBE` did not poll `isIrLeftOnLine()`/`isIrRightOnLine()`.
   - `PROBE_MS = 45` ms (~1.5 cm) was shorter than the 2.0 cm perpendicular turn bar, leaving `CENTER_MASK` (`S3/S4`) still on the turn bar at `evaluateJunction()`. Under `POLICY_RIGHT` (`T_RIGHT -> T_STRAIGHT -> T_LEFT`), `chooseTurn()` picked `T_STRAIGHT` (`JPROBE -> FOLLOW`), driving off the 90° left turn into `LOST`.
   - `JUNC_COOLDOWN_MS = 100` ms was also too short after `UTURN`/`PIVOT`, allowing angled re-entry IR hits to trigger brief false `JPROBE`s.

3. **False code detection on curve (`5.9s` / `t=12.67s`)**:
   - `isLeftHalfWideTrigger()` / `isRightHalfWideTrigger()` allowed `S4 || S5` (`S3 || S2`) with `>= 3` bits, and `entryAligned` checked `lastPosition` (already overwritten in `readQTRLine()` with the current tick's `position`) with loose tolerances (`< 600`, `|pidOutputOut| < 75`, `90 ms`).
   - An angled 2 cm curve triggered `oneSideWide` on a single tick and immediately disabled PID (`driveStraightEncoderSyncGuarded`), driving straight off the curve into `DECODE` and `LOST`.

4. **Ignored `0000` (4 white spaces after `9.1s`)**:
   - In `runLost()` (`LP_GAP_PROBE`), `emitDecodedCode()` was explicitly gated by `if (bitC == 0 && bitD == 0 && (bitA || bitB))`, suppressing `0000`. It now emits `$CODE,0000` when a full ~6 cm white gap is followed by centered exit-line reacquisition (while still avoiding false `0000` on dead-ends).

5. **False code detection at right 90° turn (`12s` / `t=19.04s`, repeated at `34.9s`)**:
   - `oneSideWide` fired before the outboard IR `D32` reached/latched (`IR_JUNC_CONFIRM = 4`) on the right 90° turn, locked straight driving (`codeCandActive`), and paused `branchCandidate` junction detection.
   - Inside `ST_DECODE_CODE` (`decodePhase == 0`), the abort check required `irLeftLatched && irRightLatched` (both IRs), so a 90° turn (single IR) never aborted back to `startJunction()`.

6. **Wrong decode on `0011` -> `0101` (`13s` / `t=19.08s`)**:
   - Driven primarily by failing to pivot at the preceding right 90° turn (`12s`), causing the robot to enter `0011` skewed right (`pos = 6029`, `err = +2212`, `irR = 1`), plus Row-2 exit-line bleed before Row-2 voting stopped.

---
