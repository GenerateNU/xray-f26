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
3. **Send one face at a time.** Send `SCAN`, wait for `END <face>`, then send the next face. The board has no queue: a `SCAN` during a scan gets `ERR`.
4. **Never send `SCAN` while the board is in the Error state (after `ERR CRITICAL`).** It is accepted with `OK`, then runs on its own as soon as the next `HOME` succeeds. Send `HOME`, wait for `HOMED`, then send `SCAN`. *(Firmware bug: to be fixed by rejecting SCAN in Error.)*
5. **Don't send `PAUSE` or `CANCEL` during homing unless you mean to abort it.** Either one ends homing as a failure: the app gets `ERR CRITICAL` and has to send `HOME` again.
6. **Use a timeout after `HOME`.** If no `HOMED` (or `ERR CRITICAL`) arrives in a few minutes, treat it as failed: power-up can fail silently in the Error state (e.g. e-stop still pressed).
7. **Be careful with long X/Y jogs.** The max jog (8000 steps) is about 628 mm on X/Y at about 78 mm/s, and nothing stops it except the home switch. Start with small step counts (e.g. 100–400).
8. **No newline inside the STX/ETX frame, uppercase only, no extra spaces.** `HOME\n` or `home` gets `ERR`.
9. **Don't push the X/Y carriages while the board is idle.** X and Y release (no holding current) 1 s after the last move and re-energize automatically before the next one. If a carriage is moved by hand while released, the board's position is wrong: send `HOME` again before scanning. Z always stays held.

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
| SCAN | `SCAN <threshold> <face> <checksum>` | `SCAN 0 1 3` | Scan one face (1–5). |
| JOG | `JOG <axis> <dir> <steps>` | `JOG X 1 400` | Move one axis a fixed number of steps. |
| STOP | `STOP` | `STOP` | Stop all motion **and cut motor power**. Must HOME again after. |
| PAUSE | `PAUSE` | `PAUSE` | Stop the current motion; motors stay powered. |
| CANCEL | `CANCEL` | `CANCEL` | Same as PAUSE, and also drops a SCAN that was accepted but not started yet. |
| RESUME | `RESUME` | `RESUME` | **Not implemented**: replies `OK` and does nothing. |

#### SCAN details

- `threshold`: integer. Parsed but **not used yet**.
- `face`: integer `1`–`5`. Face meanings are placeholders (1 top, 2 front, 3 right, 4 back, 5 left), to be confirmed.
- `checksum` = `(2 + threshold + face) & 0xFF` (2 = the STX byte value).

| threshold | face | checksum | Command |
|---|---|---|---|
| 0 | 1 | 3 | `SCAN 0 1 3` |
| 0 | 2 | 4 | `SCAN 0 2 4` |
| 0 | 3 | 5 | `SCAN 0 3 5` |
| 0 | 4 | 6 | `SCAN 0 4 6` |
| 0 | 5 | 7 | `SCAN 0 5 7` |
| 2 | 5 | 9 | `SCAN 2 5 9` |

`ERR` if: wrong format, bad checksum, face not 1–5, or the board is already moving / already has a scan waiting.

#### JOG details

- `axis`: `X`, `Y` or `Z` (uppercase).
- `dir`: `0` or `1`. `0` = toward the home switch, `1` = away (**to be confirmed on the gantry**).
- `steps`: `1`–`8000` microsteps. Speed is fixed: 1 step per ms.
  - X / Y: 12.73 steps per mm → 8000 steps ≈ 628 mm, ≈ 78 mm/s
  - Z: 300.8 steps per mm → 8000 steps ≈ 27 mm, ≈ 3.3 mm/s
- `OK` means the move **started**, not finished. There is no "jog done" message.
- Does not require homing, but the drivers must be powered (`ERR` after STOP / an error, so send `HOME` first).
- `ERR` if another move is running.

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
| `START <face>` | The board started scanning that face, e.g. `START 2`. |
| `END <face>` | That face finished, e.g. `END 2`. The board is ready for the next `SCAN`. |
| `ERR NOT_HOMED` | A `SCAN` was accepted (`OK`) but the board isn't homed. Send `HOME`, then the `SCAN` again. |
| `ERR STOPPED` | The scan was ended by `STOP`, `PAUSE` or `CANCEL`. |
| `ERR LIMIT` | A limit switch or the e-stop fired during a scan. Always followed by `ERR CRITICAL`. |
| `ERR CRITICAL` | The board shut the motors down (limit switch, e-stop, driver fault, homing failed, or power-up failed). Send `HOME` to recover. |

**Note:** the `ERR` reply to a command never says *why*. The reason (`ERR BAD_CHECKSUM`, `ERR BUSY`, `ERR BAD_FACE`, `ERR NOT_POWERED`, …) only goes to the debug UART.

---

## 5. Typical sequences

### Normal multi-face scan

The app holds the face queue: send one face, wait for `END <face>`, then send the next.

```
App → Board          Board → App
-----------          -----------
HOME                 OK
                     HOMED            (can take minutes: homing is slow)
SCAN 0 1 3           OK
                     START 1
                     END 1
SCAN 0 2 4           OK
                     START 2
                     END 2
...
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

### Limit switch / e-stop during a scan

```
                     START 1
                     ERR LIMIT
                     ERR CRITICAL     (motors off)
HOME                 OK               (after the e-stop is released)
                     HOMED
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
| **Scanning** | `STOP`, `PAUSE`, `CANCEL`. `SCAN`, `JOG` and `HOME` → `ERR`. |
| **Face done** (after `END <face>`) | Next `SCAN`, `HOME`, `JOG`. After **2 minutes** with no `SCAN` the board powers the motors down (no message is sent). |
| **Powered down** (after the 2 min timeout) | `HOME` or `SCAN` powers up and re-homes (`OK` … `HOMED`). A `SCAN` here is **not** remembered: send it again after `HOMED`. |
| **Error** (after `ERR CRITICAL`) | Only `HOME` recovers. |

The board does **not** start homing on boot; the app must send `HOME` first.

---

## 7. Known gaps

- No message when the board boots or is ready: the app should send `HOME` once connected.
- No message when the board powers down after the 2-minute timeout.
- In the Error state, if `HOME` fails to power up (e.g. e-stop still pressed), the app gets `OK` and then nothing more. Treat a missing `HOMED` (after a timeout) as a failure.
- A `SCAN` sent while in the Error state gets `OK` and then runs automatically after the next successful `HOME`. Don't send `SCAN` while in Error.
- `RESUME` is not implemented; `threshold` is not used yet.
- The non-critical radiation case (rescan a problem area) is not implemented.
