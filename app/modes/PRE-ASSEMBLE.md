# PRE-ASSEMBLE mode

**Trigger:** the user says "run pre-assemble mode" (or "pre-assemble", "switch to pre-assemble").

## What this mode is
- **`HOME` homes X, then Y. Z is NOT homed: you set Z's height by jogging.**
  - Wherever Z is when a `SCAN` starts becomes the scan height. Jog Z before or after `HOME`, any time before `SCAN`.
  - Z gets no soft limits.
- `JOG` works on X, Y **and Z**.
- `SCAN` needs `HOMED` first. Each face drives X/Y to its start corner, and **Z stays at the height you jogged it to**.
  - Faces 2–5 step over on Z, about 31 mm away from Z's switch, counted from that height. Each next face comes back to it.
  - Face 1 only moves X/Y.
- Limit switches, back-off, e-stop and `RESET` work as in every mode, Z's switch included:
  - A switch stops motion and drives the axis away from it.
  - The e-stop stops everything.
  - The app recovers with `RESET`, which checks the e-stop is released first.
- Use it while Z isn't assembled or trusted yet, and X/Y homing is what's being tested.

## Steps (Claude)
1. Run `git status --short`. Note any uncommitted work, and don't touch it. This mode changes exactly one line: `RUN_MODE` in `app/src/xyzmotors/run_mode.h`.
2. Build:
   ```
   app/modes/build_mode.sh pre-assemble
   ```
   This is the user's own setup (west + Zephyr SDK, from `zephyrproject`), and it overwrites their usual `zephyrproject/build/`. It must print `run_mode.h: #define RUN_MODE ... MODE_PRE_ASSEMBLE` and `OK: pre-assemble built`.
3. Verify the binary really is pre-assemble mode:
   ```
   strings /Users/amy/gen-fwe/zephyrproject/build/zephyr/zephyr.elf | grep -c "PRE-ASSEMBLE: Z not homed"   # must be 1
   ```
4. **Don't change any other code.** If the build fails, show the error and stop. Don't "fix" code unless the user asks.
5. Do **not** change `USE_REAL_DIMENSIONS` (motor_limit.h) unless the user says to. It stays on the test numbers.
6. Hand over: give the file to flash and the test checklist below.

## Hand-over to the user
**Flash:** `/Users/amy/gen-fwe/zephyrproject/build/zephyr/zephyr.hex` (your usual build folder; or `.bin` / `.elf`, whichever your flasher uses).
**Boot:** the debug UART prints `RUN MODE: PRE-ASSEMBLE`.

**Status LED at power-on:**
- 3 blinks, then quiet: booted fine.
- 2 blinks repeating: waiting for motor power (check the motor supply and e-stop). It retries for about 10 s, then gives up and goes to fast blinking. Fix the cause, then send `RESET`.
- Fast steady blinking: error state. Send `RESET`.

**Test checklist** (hand on the e-stop):

| # | Send | Expect |
|---|---|---|
| 1 | `JOG X 0 100`, `JOG Y 0 100` | Each moves **toward** its switch. If not, tell Claude which axis, so its `LIMIT_TOWARD_DIR` gets flipped. **Do this before step 2** |
| 2 | Jog X and Y fairly close to their switches, then `HOME` | `OK`. X homes, then Y: each approaches, backs off, approaches slowly, then backs off 10 mm. Then `HOMED`. **Z doesn't move.** At 4 mm/s this can take minutes |
| 3 | `JOG Z 1 300` | Z moves. Z works, it just isn't homed |
| 4 | `JOG X 0 400` (toward the switch, after homing) | `ERR`: the board refuses moves behind the homed zero |
| 5 | Jog an axis into its switch (before homing, or Z any time) | `LIMIT_BACKOFF <axis>`, then `LIMIT_CLEAR <axis>`, then `ERR CRITICAL` |
| 6 | `RESET` | `OK`, then `READY`. Send `HOME` again before scanning |
| 7 | Press the e-stop during a move | `ERR ESTOP`, then `ERR CRITICAL` |
| 8 | `RESET` while pressed, then release and `RESET` again | `ERR ESTOP_PRESSED`, then `READY` |
| 9 | Jog Z to the height you want, `HOME`, wait for `HOMED`, then `SCAN 0 1 3` | X/Y drive to face 1's (test) corner, **Z doesn't move**, then `START 1` … `DONE` |
| 10 | Jog Z to a different height, then `SCAN 0 1 3` again | The scan runs at the new Z height |

**Careful:**
- Faces 2–5 move Z up to about 31 mm **away from its switch**, with no far-end limit on Z. Leave that much room above the jogged height, or scan face 1 only.
- If an axis's direction is wrong, `HOME` drives it **away** from the switch, and it only gives up after about 10 minutes. Do step 1 first, and keep a hand on the e-stop.
- The switch reacts about 0.5 s late, so the axis drives about 2 mm into it while homing.
