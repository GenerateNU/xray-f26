# Main Board ↔ App Serial Protocol

How the app talks to the main board firmware: what the app sends, what the board replies, and in what order.

> **Status: draft.** Message names are placeholders until confirmed with Deven (see `MSG_*` in `src/main.c`).
> Source of truth: `src/xyzmotors/serial_conn.c`, `src/xyzmotors/motion_commands.c`, `src/main.c`.

---

## 1. Connection

| | |
|---|---|
| Link | USB CDC-ACM (shows up as a virtual serial port) |
| USB names | Manufacturer `X-Ray Team`, product `X-Ray Main Board` |
| Baud rate | Ignored (USB virtual port); any value works |
| Debug output | Separate UART (`lpuart1`). Detailed error reasons only appear there, **not** on the app port |

---

## 2. App rules

Follow these on the app side, or the board will lose commands or do things you didn't ask for.

1. **Wait for `OK` or `ERR` before sending the next command.** The board holds only one waiting command; a second one sent too early replaces the first, and the first is lost.
2. **Send `HOME` once connected, and wait for `HOMED` before the first `SCAN`.** The board doesn't home on boot and doesn't announce that it's ready.
3. **Send every face of a scan in one `SCAN`** (e.g. `SCAN 0 12345 17` for all five). The board runs them back to back with a 5 s rest in between, and sends `PROGRESS` after each face and `DONE` at the end. Wait for `DONE` (or an `ERR ...`) before the next `SCAN`: a `SCAN` while one is running gets `ERR`.
4. **`SCAN` is only accepted when the board is idle or done with a scan.** While homing, scanning, resting between faces, powered down, or in the Error state, `SCAN` gets `ERR`. After `ERR CRITICAL`: send `RESET` (wait for `READY`) to jog again, or `HOME` (wait for `HOMED`) before the next `SCAN`.
5. **Don't send `PAUSE` or `CANCEL` during homing unless you mean to abort it.** Either one ends homing as a failure: the app gets `ERR CRITICAL` and has to send `HOME` again.
6. **Use a timeout after `HOME`.** Homing runs at ~4 mm/s, so a full home from the far corner can take ~15 min. If no `HOMED` (or an `ERR ...`) arrives in that time, treat it as failed.
7. **Be careful with long X/Y jogs.** The max jog (8000 steps) is about 628 mm on X/Y at about **157 mm/s**. Until the board is really homed (and axis lengths are set), nothing stops a jog except the home switch, and the switch reacts ~0.5 s late (~78 mm at jog speed). Start with small step counts (e.g. 100–400), especially near a switch.
8. **No newline inside the STX/ETX frame, uppercase only, no extra spaces.** `HOME\n` or `home` gets `ERR`.
9. **Don't push the carriages while the board is idle.** X, Y and Z release (no holding current) 1 s after their last move and re-energize automatically before the next one. If a carriage is moved by hand while released, the board's position is wrong: send `HOME` again before scanning. (Z relies on its 30:1 gearbox to hold the sensor up while released.)

---

## 3. App → Board (commands)

### Framing

Every command is wrapped in STX/ETX bytes:

```
0x02  <ASCII command text>  0x03
STX                         ETX
```

- **No newline** inside the frame: `"HOME\n"` will not match `HOME`.
- Commands are **case-sensitive** and must match exactly (no extra spaces).
- Max **31 characters** between STX and ETX; longer text is cut off.
- Bytes outside a frame are ignored.

### One command at a time

The board holds **one** pending command. If the app sends a second command before the board has read the first, the first is lost.
**Always wait for `OK` or `ERR` before sending the next command.**

### Command list

| Command | Format | Example | What it does |
|---|---|---|---|
| HOME | `HOME` | `HOME` | Power up drivers (if off) and home Z → X → Y. Required before any scan. |
| SCAN | `SCAN <threshold> <faces> <checksum>` | `SCAN 0 1 3`, `SCAN 0 12345 17` | Scan one or more faces (1–5), in the order given. |
| JOG | `JOG <axis> <dir> <steps>` | `JOG X 1 400` | Move one axis a fixed number of steps. |
| STOP | `STOP` | `STOP` | Stop all motion **and cut motor power**. Must HOME again after. |
| RESET | `RESET` | `RESET` | **Only in the Error state** (after `ERR CRITICAL`). Powers the motors back up **without homing**, after checking the e-stop is really released. Replies `OK`, then `READY` (or `ERR ESTOP_PRESSED` / `ERR NO_MOTOR_POWER` / `ERR DRIVER_FAULT`). `ERR` if the board isn't in the Error state. |
| PAUSE | `PAUSE` | `PAUSE` | Stop the current motion; motors stay powered. |
| CANCEL | `CANCEL` | `CANCEL` | Same as PAUSE, and also drops a SCAN that was accepted but not started yet. |
| RESUME | `RESUME` | `RESUME` | **Not implemented**: replies `OK` and does nothing. |

#### SCAN details

- `threshold`: integer. Parsed but **not used yet**.
- `faces`: one digit per face, no spaces, 1 to 5 digits, each face at most once. Faces run **in the order written** (`31` = face 3, then face 1). Face meanings are placeholders (1 top, 2 front, 3 right, 4 back, 5 left), to be confirmed.
- `checksum` = `(2 + threshold + sum of the face numbers) & 0xFF` (2 = the STX byte value). For one face this is the same as before.

| threshold | faces | checksum | Command |
|---|---|---|---|
| 0 | 1 | 3 | `SCAN 0 1 3` |
| 0 | 2 | 4 | `SCAN 0 2 4` |
| 0 | 5 | 7 | `SCAN 0 5 7` |
| 2 | 5 | 9 | `SCAN 2 5 9` |
| 0 | 12 | 5 | `SCAN 0 12 5` |
| 0 | 123 | 8 | `SCAN 0 123 8` |
| 0 | 12345 | 17 | `SCAN 0 12345 17` |
| 0 | 54321 | 17 | `SCAN 0 54321 17` |

`ERR` if: wrong format, bad checksum, a face not 1–5, a face listed twice, more than 5 faces, the board isn't idle / done (see rule 4), a JOG is still moving, or a scan is already waiting.

**What a multi-face scan does:** for each face, the board drives to the face's start corner (Z, then X, then Y), runs the raster, and sends `START` / `END` / `PROGRESS`. Between two faces it **rests 5 s** with every axis released, so the motors cool down. `STOP`, `PAUSE` and `CANCEL` also work during the rest. A stop or an error drops the faces that haven't run yet. To continue, send a new `SCAN` with the faces left (e.g. after `PROGRESS 2 5` of `12345`, send `SCAN 0 345 14`).

#### JOG details

- `axis`: `X`, `Y` or `Z` (uppercase).
- `dir`: `0` or `1`. `0` = toward the home switch, `1` = away (**to be confirmed on the gantry**).
- `steps`: `1`–`8000` microsteps. The move ramps up from a slow start to 2 steps per ms (top speed), then ramps back down before the end.
  - X / Y: 12.73 steps per mm → 8000 steps ≈ 628 mm, ≈ 157 mm/s
  - Z: 300.8 steps per mm → 8000 steps ≈ 27 mm, ≈ 6.7 mm/s
- `OK` means the move **started**, not finished. There is no "jog done" message.
- Does not require homing, but the drivers must be powered (`ERR` after STOP / an error, so send `HOME` first).
- `ERR` if another move is running, or a scan is running.
- `ERR` if the axis is **sitting on its limit switch and the jog goes toward it** (`dir` = toward the switch). Jog the other way first.
- Once the board is **really homed** (not with `SKIP_HOMING`): `ERR` if the jog would go behind the home zero, or past the axis length (only for axes whose length is set in the firmware).

---

## 4. Board → App (replies and events)

### Format

Plain ASCII text ending in `\n`. **No STX/ETX** on replies.

### Message list

| Message | When it is sent |
|---|---|
| `OK` | Command accepted. Sent once for every command. |
| `ERR` | Command rejected (bad format, bad checksum, busy, not powered, unknown command). Sent once for every rejected command. |
| `HOMED` | Homing finished. Safe to send `SCAN`. |
| `START <face>` | The board started that face (travel to its corner, then raster), e.g. `START 2`. |
| `END <face>` | That face finished, e.g. `END 2`. |
| `PROGRESS <done> <total>` | Right after every `END`: faces finished so far / faces in this `SCAN`, e.g. `PROGRESS 2 5`. Use it for the progress bar. |
| `DONE` | Every face in the `SCAN` finished. The board is ready for the next `SCAN`. |
| `ERR NOT_HOMED` | A `SCAN` was accepted (`OK`) but the board isn't homed. Send `HOME`, then the `SCAN` again. |
| `ERR STOPPED` | The scan was ended by `STOP`, `PAUSE` or `CANCEL` (during a face or during the rest between faces). Faces not yet started are dropped. |
| `ERR LIMIT` | A limit switch or the e-stop fired during a scan. Always followed by `ERR CRITICAL`. |
| `ERR REFUSED` | A scan move was refused **before it started**: it would drive an axis into a switch that's already pressed, or (when homed) outside the axis travel. Nothing hit anything and the motors stay on. The face's corner/size doesn't fit the gantry's position: JOG away / fix the face, then `SCAN` again. |
| `LIMIT_BACKOFF <axis>` | A limit switch fired on that axis (`X`, `Y` or `Z`). The board is now driving it **away** from the switch until the switch lets go, then 20 mm further. |
| `LIMIT_CLEAR <axis>` | Back-off done: the axis is off its switch and clear of it. Followed by `ERR CRITICAL`. |
| `ERR LIMIT_STUCK <axis>` | Back-off failed: the switch still reads pressed after 100 mm (stuck / miswired), or the back-off was stopped. Followed by `ERR CRITICAL`. Check the switch before going on. |
| `ERR ESTOP` | The e-stop was pressed (or the motor power latch dropped). Followed by `ERR CRITICAL`. Release it, then send `RESET` or `HOME`. |
| `ERR CRITICAL` | The board shut the motors down (limit switch, e-stop, driver fault, homing failed, or power-up failed). Send `RESET` (no homing) or `HOME` to recover. |
| `READY` | `RESET` worked: motors powered, back in Idle. `JOG` works. `SCAN` needs `HOME` first (except in JOGGING mode). |
| `ERR ESTOP_PRESSED` | `RESET` / `HOME` from the Error state (or **at boot**), but the e-stop is still pressed. Release it and send `RESET`. |
| `ERR NO_MOTOR_POWER` | Same, but the motor power latch didn't turn on (motor supply off?). |
| `ERR DRIVER_FAULT` | Same, but a motor driver failed its checks (not connected / faulted). |

**At boot:** the board tries to power the motors for about 10 s. If it still can't (e-stop pressed, motor supply off, a driver missing), it starts in the **Error state** and sends the reason (`ERR ESTOP_PRESSED` / `ERR NO_MOTOR_POWER` / `ERR DRIVER_FAULT`), then `ERR CRITICAL`. The USB link works the whole time. Fix the cause, then send `RESET` (→ `READY`). If the app connects after boot, it may have missed those messages: a `JOG` getting `ERR` and a `RESET` getting `OK` means the board was in the Error state.

**Note:** the `ERR` reply to a command never says *why*. The reason (`ERR BAD_CHECKSUM`, `ERR BUSY`, `ERR BAD_FACE`, `ERR NOT_POWERED`, `ERR INTO_SWITCH`, `ERR SOFT_LIMIT`, …) only goes to the debug UART.

**Homing:** each axis approaches its switch, backs off, approaches slowly, then **pulls off ~10 mm** and sets its zero there, so no switch is left pressed after `HOMED`.

---

## 5. Typical sequences

### Normal multi-face scan

One `SCAN` with every face. The board runs them in order, resting 5 s between faces.

```
App → Board          Board → App
-----------          -----------
HOME                 OK
                     HOMED            (can take minutes: homing is slow)
SCAN 0 123 8         OK
                     START 1
                     END 1
                     PROGRESS 1 3
                                      (5 s rest: motors released)
                     START 2
                     END 2
                     PROGRESS 2 3
                                      (5 s rest)
                     START 3
                     END 3
                     PROGRESS 3 3
                     DONE
```

### Single face

```
SCAN 0 2 4           OK
                     START 2
                     END 2
                     PROGRESS 1 1
                     DONE
```

### Stop during a scan

```
SCAN 0 1 3           OK
                     START 1
STOP                 OK
                     ERR STOPPED      (motors now off)
HOME                 OK
                     HOMED
```

With `PAUSE` instead of `STOP`, the motors stay on and the board stays homed: send the same `SCAN` again to **restart the face from the beginning**.

### Limit switch during a scan or a jog

```
                     START 1
                     ERR LIMIT        (scan only; a jog goes straight to LIMIT_BACKOFF)
                     LIMIT_BACKOFF X  (driving X away from its switch)
                     LIMIT_CLEAR X    (off the switch + 20 mm clear)
                     ERR CRITICAL     (motors off)
RESET                OK
                     READY            (jog again)   -- or HOME → HOMED before the next SCAN
```

### E-stop

```
                     ERR ESTOP
                     ERR CRITICAL     (motors off)
RESET                OK               (e-stop still pressed)
                     ERR ESTOP_PRESSED
RESET                OK               (after releasing it)
                     READY
```

### Scan before homing

```
SCAN 0 1 3           OK
                     ERR NOT_HOMED
```

---

## 6. Board states (what the app can expect)

| Board state | Commands that do something |
|---|---|
| **Idle** (after boot, after `ERR STOPPED`) | `HOME`, `SCAN` (needs homed), `JOG` |
| **Homing** | `STOP` / `PAUSE` / `CANCEL` abort homing → `ERR CRITICAL`. Others → `ERR`. |
| **Scanning** (between `START` and `END`) | `STOP`, `PAUSE`, `CANCEL`. `SCAN`, `JOG` and `HOME` → `ERR`. |
| **Resting between faces** (after `PROGRESS`, before the next `START`) | Same as Scanning: `STOP`, `PAUSE`, `CANCEL` end the scan (`ERR STOPPED`). `SCAN`, `JOG` and `HOME` → `ERR`. |
| **Scan done** (after `DONE`) | Next `SCAN`, `HOME`, `JOG`. After **60 minutes** with no `SCAN` the board powers the motors down (no message is sent). |
| **Powered down** (after the 60 min timeout) | `HOME` powers up and re-homes (`OK` … `HOMED`). `JOG` powers up and jogs. `SCAN` → `ERR`: send `HOME`, wait for `HOMED`, then `SCAN`. |
| **Error** (after `ERR CRITICAL`) | `RESET` (→ `READY`, no homing) or `HOME` (→ `HOMED`) recovers. Both refuse while the e-stop is pressed (`ERR ESTOP_PRESSED`). `SCAN` and `JOG` → `ERR`. |

The board does **not** start homing on boot; the app must send `HOME` first.

**Run modes** (set in the firmware, `app/src/xyzmotors/run_mode.h`; see `app/modes/`):

| Mode | `HOME` does | `SCAN` |
|---|---|---|
| JOGGING | nothing moves, replies `HOMED` | allowed any time, starts where the gantry sits |
| PRE-ASSEMBLE | homes X, then Y (**not Z**) | after `HOMED`. Z stays at the height it was jogged to (that height = the scan height) |
| ASSEMBLE | homes Z, then X, then Y | after `HOMED` |

Limit switches, back-off, e-stop and `RESET` work the same in every mode.

---

## 7. Known gaps

- No message when the board boots or is ready: the app should send `HOME` once connected.
- No message when the board powers down after the 60-minute timeout.
- No message at the start or end of the 5 s rest between faces (the app can show "resting" between `PROGRESS` and the next `START`).
- `RESUME` is not implemented, so a stopped multi-face scan can't continue mid-face: send a new `SCAN` with the faces left. `threshold` is not used yet.
- The non-critical radiation case (rescan a problem area) is not implemented.

## Extra info lines: `REASON` and `BOOT`

The reply to a command is still exactly `OK` or `ERR`. Two info lines can come just before it:

| Line | When | Example |
|---|---|---|
| `REASON <why> [axis]` | right before an `ERR` | `REASON INTO_SWITCH Z`, `REASON BUSY Y`, `REASON NOT_POWERED Y`, `REASON SOFT_LIMIT X`, `REASON BAD_CHECKSUM` |
| `BOOT <cause...>` | once, before the reply to the first command after the board starts | `BOOT BROWNOUT PIN`, `BOOT SOFTWARE`, `BOOT WATCHDOG` |

`BOOT` on the STM32G4: a normal power-on also shows `BROWNOUT PIN` (the chip has no separate power-on flag). If you see `BOOT BROWNOUT ...` after the board reconnects on its own, without anyone touching its power, the 3.3 V supply sagged.

Apps that only look for `OK` / `ERR` keep working: these lines are just logged as events.
