# JOGGING mode

**Trigger:** the user says "run jogging mode" (or "jogging", "switch to jogging").

## What this mode is
- **No homing.** `HOME` doesn't move anything. It just powers the drivers up and replies `HOMED`.
- `JOG` works on X, Y and Z.
- `SCAN` works any time. It starts from wherever the gantry is sitting, which counts as the first face's start corner.
- Limit switches and the e-stop work as in every mode:
  - A switch **stops the move** and the app gets `LIMIT <axis>`. The board waits 3 s, nudges that axis 5 mm away from the switch, then takes commands again. Motors stay on, the next jog goes either way.
  - The e-stop stops everything (Error state). The app recovers with `HOME`, which checks the e-stop is released first.
- Use it when you only want to move things around by hand, with no homing involved.

## Steps (Claude)
1. Run `git status --short`. Note any uncommitted work, and don't touch it. This mode changes exactly one line: `RUN_MODE` in `app/src/xyzmotors/run_mode.h`.
2. Build:
   ```
   app/modes/build_mode.sh jogging
   ```
   This is the user's own setup (west + Zephyr SDK, from `zephyrproject`), and it overwrites their usual `zephyrproject/build/`. It must print `run_mode.h: #define RUN_MODE ... MODE_JOGGING` and `OK: jogging built`.
3. Verify the binary really is jogging mode:
   ```
   strings /Users/amy/gen-fwe/zephyrproject/build/zephyr/zephyr.elf | grep -c "SKIP_HOMING: not moving"   # must be 1
   ```
4. **Don't change any other code.** If the build fails, show the error and stop. Don't "fix" code unless the user asks.
5. Don't touch `USE_REAL_DIMENSIONS` (motor_limit.h): it follows the mode. JOGGING uses no lengths; PRE-ASSEMBLE / ASSEMBLE use the real travel (X 1150, Y 1900, Z 850 mm), so after `HOME` moves past the far end are refused.
6. Hand over: give the file to flash and the test checklist below.

## Hand-over to the user
**Flash:** `/Users/amy/gen-fwe/zephyrproject/build/zephyr/zephyr.hex` (your usual build folder; or `.bin` / `.elf`, whichever your flasher uses).
**Boot:** the debug UART prints `RUN MODE: JOGGING`.

**Status LED at power-on:**
- 3 blinks, then quiet: booted fine.
- 2 blinks repeating: waiting for motor power (check the motor supply and e-stop). It retries for about 10 s, then gives up and goes to fast blinking. Fix the cause, then send `HOME`.
- Fast steady blinking: error state. Send `HOME`.

**Test checklist** (hand on the e-stop):

| # | Send | Expect |
|---|---|---|
| 1 | `JOG X 0 100`, `JOG Y 0 100`, `JOG Z 0 100` | Each moves **toward** its switch. If not, tell Claude which axis, so its `LIMIT_TOWARD_DIR` gets flipped |
| 2 | `HOME` | `OK`, `HOMED`, nothing moves |
| 3 | Small jogs toward a switch until it hits | `LIMIT X`, the axis stops, 3 s later it nudges 5 mm away. Next jog works in either direction |
| 4 | Press the e-stop during a jog | `ERR ESTOP`, then `ERR CRITICAL` |
| 5 | `HOME` with the e-stop still pressed | `OK`, then `ERR ESTOP_PRESSED` |
| 6 | Release the e-stop, then `HOME` | `OK`, then `HOMED` |
| 7 | Jog to a face corner, then `SCAN 0 1 3` | `OK`, `START 1`, `END 1`, `PROGRESS 1 1`, `DONE` |

**Careful:** the switch reacts about 0.5 s late, which is about 78 mm at jog speed. Use small jogs (100–400 steps) near the switches.
