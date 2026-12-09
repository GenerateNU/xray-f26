# Limit switches: directions, refusals and recovery

How the firmware on `mainxyz` handles the limit switches right now. It applies to every run mode (JOGGING, PRE-ASSEMBLE, ASSEMBLE).

---

## 1. Which direction is "toward the switch"

Set in `app/src/xyzmotors/motor_limit.h`:

| Axis | Toward the switch | Away from the switch |
|---|---|---|
| **X** | `JOG X 1 …` (plus) | `JOG X 0 …` (minus) |
| **Y** | `JOG Y 1 …` (plus) | `JOG Y 0 …` (minus) |
| **Z** | `JOG Z 0 …` (minus) | `JOG Z 1 …` (plus) |

```c
#define LIMIT_TOWARD_DIR_X  1
#define LIMIT_TOWARD_DIR_Y  1
#define LIMIT_TOWARD_DIR_Z  0
```

These are **assumptions until checked on the gantry.** Which way a motor physically turns depends on its wiring. If an axis is wrong, flip its value (0 ↔ 1) and rebuild.

> The app's `serial_manager.py` `jog()` docstring still says "dir 0 = toward the home switch". That's now backwards for X and Y. It's only the wording; the commands it sends are unchanged.

---

## 2. When a switch counts as "pressed"

The switch pins are set for **normally-closed (NC)** switches (`mainboard.dts`):

```
limit-gpios = <... (GPIO_ACTIVE_HIGH | GPIO_PULL_UP)>;
```

| Switch | Circuit | Pin | Firmware reads |
|---|---|---|---|
| free | closed to GND | low | not pressed |
| pressed | open | high (pull-up) | **pressed** |
| wire broken / unplugged | open | high | **pressed** (fails safe) |

If a switch is actually **normally-open**, it reads "pressed" while free, and its interrupt fires when the switch is **let go** instead of when it's hit. Fix: set that axis back to `GPIO_ACTIVE_LOW`.

### Seeing the switches live

The board reports the switches to the app as lines like:
```
SWITCH X HIGH PRESSED
SWITCH Y LOW FREE
```
- `HIGH` / `LOW` is the **raw pin level**.
- `PRESSED` / `FREE` is what the firmware makes of it, using the polarity above.

| When | What gets sent |
|---|---|
| a switch changes state | one line for that switch |
| the app's first command after startup | all three, after the `BOOT …` line |
| the app sends `SWITCHES` | all three, then `OK` |

The app prints every line it receives (`board → app: …`), so these show up in its terminal without any app changes.

**Polarity check:** with a switch free you want `LOW FREE`. Pressed, you want `HIGH PRESSED`. If a free switch shows `HIGH PRESSED`, it's normally-open or its wire is broken.

---

## 3. Nothing gets refused because of a switch

Every direction is always allowed, even with a switch pressed. There's no "won't jog toward a pressed switch" check anymore.

**Careful:** the switch interrupt only fires on the change **to** "pressed". If an axis is already sitting on its switch, a jog further toward it is **not stopped**. It drives into the hard stop.

Other refusals that aren't about the switches:

| Reason | When |
|---|---|
| `REASON BUSY <axis>` | the previous jog is still moving |
| `REASON NOT_POWERED <axis>` | drivers are off (after a STOP, an e-stop, or a driver fault) |
| `REASON SOFT_LIMIT <axis>` | only once really homed and the move would leave the travel. Never in JOGGING mode |

---

## 4. What happens when a switch is hit

| Step | Board does | App sees |
|---|---|---|
| 1 | Switch becomes pressed: stepping stops at once (interrupt) | `LIMIT X` |
| 2 | Stands still for **3 s** (`LIMIT_PAUSE_MS`) | — |
| 3 | Nudges that axis **5 mm away** from the switch (`LIMIT_NUDGE_MM`) | `SWITCH X LOW FREE` if that got it off the switch |
| 4 | Back to normal: waits for commands. Motors stay on, **no Error state** | — |

- Commands sent during those ~3 s wait and run right after. Only the last one is kept.
- During a **scan**, the scan ends: `LIMIT X`, the pause and nudge, then `ERR STOPPED`. Jog away and send `SCAN` again.
- **Timing:** the switch takes about 0.5 s to report. At jog speed (157 mm/s on X/Y) the axis travels about **78 mm** past the trip point before it stops.
- Both numbers are in `app/src/xyzmotors/motor_limit.h`.

---

## 5. Getting out of an error

A limit switch no longer causes an error, so there's nothing to recover from. The `RESET` command is **gone**.

The e-stop and driver faults still go to the Error state (`ERR CRITICAL`, motors off). The app recovers with **`HOME`**, which is what its Rehome button sends:

| App sends | Board does | Reply |
|---|---|---|
| `HOME` | checks the e-stop is released, powers back up, then homes (JOGGING: fake, nothing moves) | `OK`, then `HOMED` |
| `HOME` with the e-stop still pressed | stays in Error | `OK`, then `ERR ESTOP_PRESSED` |

---

## 6. Open items

- [ ] **Confirm each axis's toward-switch direction** on the gantry (hand on the e-stop): jog onto the switch, and after the 3 s pause the nudge should move the axis **off** it (`SWITCH X LOW FREE`).
- [ ] **Confirm every switch is normally-closed:** with nothing touching it, each axis should jog both ways.
- [ ] **A wrong direction matters for the nudge:** it moves 5 mm **into** the switch instead of away.
- [ ] **Nothing stops a jog toward a switch that's already pressed** (section 3).
- [ ] **No far-end switches:** in PRE-ASSEMBLE / ASSEMBLE the far end is protected by the soft limit after `HOME` (real travel X 1150, Y 1900, Z 850 mm). In JOGGING mode, only the e-stop protects it.
- [ ] **App side:** handle the `LIMIT <axis>`, `SWITCH …` and `REASON …` lines (they only get printed for now).
