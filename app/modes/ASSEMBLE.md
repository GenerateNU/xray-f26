# ASSEMBLE mode

**Trigger:** the user says "run assemble mode" (or "assemble", "full test mode").

## What this mode is
- **Full homing:** `HOME` homes Z first (lifting the sensor out of the way), then X, then Y.
- `JOG` works on X, Y and Z.
- `SCAN` needs `HOMED` first. Each face drives to its start corner: Z first, then X, then Y.
- Limit switches, back-off, e-stop and `RESET` work as in every mode:
  - A switch stops motion and drives the axis away from it.
  - The e-stop stops everything.
  - The app recovers with `RESET`, which checks the e-stop is released first.
- Use it for full-machine testing once Z is assembled.

## Steps (Claude)
1. Run `git status --short`. Note any uncommitted work, and don't touch it. This mode changes exactly one line: `RUN_MODE` in `app/src/xyzmotors/run_mode.h`.
2. Build:
   ```
   app/modes/build_mode.sh assemble
   ```
   This is the user's own setup (west + Zephyr SDK, from `zephyrproject`), and it overwrites their usual `zephyrproject/build/`. It must print `run_mode.h: #define RUN_MODE ... MODE_ASSEMBLE` and `OK: assemble built`.
3. Verify the binary really is assemble mode. **Both** checks must print 0, then 1:
   ```
   strings /Users/amy/gen-fwe/zephyrproject/build/zephyr/zephyr.elf | grep -c "PRE-ASSEMBLE: Z not homed"   # must be 0
   strings /Users/amy/gen-fwe/zephyrproject/build/zephyr/zephyr.elf | grep -c "homing timeout (approach)"   # must be 1
   ```
4. **Don't change any other code.** If the build fails, show the error and stop. Don't "fix" code unless the user asks.
5. Do **not** change `USE_REAL_DIMENSIONS` (motor_limit.h) unless the user says to. It stays on the test numbers. If the user asks for real dimensions, set it to `1` and rebuild. First remind them it assumes 1200 / 2000 / 914 mm is how far the carriage can actually travel, not the frame size.
6. Hand over: give the file to flash and the test checklist below.

## Hand-over to the user
**Flash:** `/Users/amy/gen-fwe/zephyrproject/build/zephyr/zephyr.hex` (your usual build folder; or `.bin` / `.elf`, whichever your flasher uses).
**Boot:** the debug UART prints `RUN MODE: ASSEMBLE`.

**Status LED at power-on:**
- 3 blinks, then quiet: booted fine.
- 2 blinks repeating: waiting for motor power (check the motor supply and e-stop). It retries for about 10 s, then gives up and goes to fast blinking. Fix the cause, then send `RESET`.
- Fast steady blinking: error state. Send `RESET`.

**Test checklist** (hand on the e-stop):

| # | Send | Expect |
|---|---|---|
| 1 | `JOG X 0 100`, `JOG Y 0 100`, `JOG Z 0 100` | Each moves **toward** its switch. If not, tell Claude which axis, so its `LIMIT_TOWARD_DIR` gets flipped. **Do this before step 3** |
| 2 | Let Z release (wait 2 s), then push down on Z by hand | It should **not** move. If it sags, tell Claude: Z needs to stay held |
| 3 | Jog all axes fairly close to their switches, then `HOME` | `OK`. Z homes, then X, then Y: each approaches, backs off, approaches slowly, then backs off 10 mm. Then `HOMED`. At 4 mm/s a full home can take minutes |
| 4 | `JOG X 0 400` (toward the switch, after homing) | `ERR`: the board refuses moves behind the homed zero |
| 5 | Jog an axis into its switch (before homing) | `LIMIT_BACKOFF <axis>`, then `LIMIT_CLEAR <axis>`, then `ERR CRITICAL` |
| 6 | `RESET` | `OK`, then `READY`. Send `HOME` again before scanning |
| 7 | Press the e-stop during a move | `ERR ESTOP`, then `ERR CRITICAL` |
| 8 | `RESET` while pressed, then release and `RESET` again | `ERR ESTOP_PRESSED`, then `READY` |
| 9 | `HOME`, wait for `HOMED`, then `SCAN 0 1 3` | `START 1` … `END 1`, `PROGRESS 1 1`, `DONE` |
| 10 | `SCAN 0 24 8` (2 faces), then `SCAN 0 12345 17` (all 5) | Each face: `START`, `END`, `PROGRESS`, with a 5 s rest between faces, then `DONE` |

**Careful:**
- **Face positions are still test placeholders.** Every face starts at the same corner, so step 10 checks the sequence, not real coverage of the object. Moving between faces goes Z first, then X/Y. With real face heights, that could drag the sensor across the object.
- If an axis's direction is wrong, `HOME` drives it **away** from the switch for minutes. Do step 1 first.
- The switch reacts about 0.5 s late, so the axis drives about 2 mm into it while homing, and about 78 mm at jog speed.
