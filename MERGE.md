# Merge: `pcb_pc_communication` → `main`

Branch: **`integrate-pcb-comm`** (cut from `main` after PR #10 brought in the XYZ motion code)

This branch merges Deven's `pcb_pc_communication` into the main board firmware, next to the XYZ motion code (jog, home, scan). It builds cleanly for `mainboard` with no warnings: 85 KB flash (16%), 23.5 KB RAM (21%). **It has not been tested on hardware yet.**

**Deven:** please check the "Your code" section, then the open decision at the end. The USB protocol has to be settled before this goes to `main`.

---

## Your code in this merge

### What runs

The main board firmware now starts your RadEye data path at boot, together with the motion code:

```
motor board --CAN--> can_rx_main --rad_q--> pc_mcu_communication_thread --pc_tx_q--> pc_tx_thread --USB--> app
```

- `can_rx`, `pc_data` and `pc_tx` are started with `K_THREAD_DEFINE` in `app/src/main.c` (priority 5, 1024 stack, same as `main_main.c`).
- `main_pcb_can_init()` is called after USB serial setup. **If CAN fails to init, the board keeps running** (it logs a warning). Motion doesn't need CAN, so jog, home and scan still work without it.
- **`pc_serial_isr_init()` is NOT called.** There's only one USB port (`cdc_acm_uart0`), and `xyzmotors/serial_conn.c` already owns its RX side for commands (`HOME`, `SCAN`, `JOG`, `STOP`, ...). Two RX callbacks can't share one port. Your `pc_rx_buf_parser()` is still in the file but nothing calls it.

### What's built and what isn't

`app/CMakeLists.txt` builds the motion code plus:
- `src/main_to_app.c`
- `src/main_pcb_can.c`

Kept in the repo but **not built**, because each one has its own `main()` and an image can only have one:
- `src/main_main.c`: your standalone main board CAN ↔ app test.
- `src/main_deven.c`: your motor board Feather → CAN test (this was your `app/src/main.c`). It needs `-b motorboard` plus `feather_to_motor.c` and `motor_pcb_can.c`.
- `src/can_debug.c`, `src/rescan_state.c`, `src/feather_to_motor.c`, `src/motor_pcb_can.c`.

`rescan_state.c` isn't built yet. Rescan has to trigger motion, so it should go through the motion state machine; see "Next steps".

### Removed

- **`app/src/motors.c`.** Motor code moved to `app/src/xyzmotors/motors.c` on `main`. Your changes to the old file were the switch to `DT_NODELABEL(driver_x/y/z)` (already in the new file) and `safe_setup()` (nothing called it).

### Config and devicetree

| File | Change |
|---|---|
| `boards/xray/mainboard/mainboard.dts` | Added your `fdcan2` node (PB12/PB13, 500 kbit/s, HSE clock) and `zephyr,canbus = &fdcan2`. PB12/PB13 don't collide with any motor pin. Your USB/CDC node was **left out** because `app/boards/mainboard.overlay` already defines `cdc_acm_uart0`, and having it in both places would make two definitions. |
| `app/prj.conf` | Union of both sides. `CONFIG_CAN=y` and `CONFIG_LOG=y` are added. **`CONFIG_CAN_LOG_LEVEL_DBG` is commented out**: with `LOG_MODE_IMMEDIATE`, logging prints on the spot and can delay the step-timer ISR that drives the motors. Turn it on locally when debugging CAN. |
| `app/prj.conf`, USB names | Kept `"X-Ray Team"` / `"X-Ray Main Board"` (yours were `"LuX-Ray"` / `"Main Board"`), because `app/APP_PROTOCOL.md` documents these names to the app. Say if the app looks for yours. |
| `app/boards/nucleo_f446re.overlay` | Took your side (the `can1` setup for the Nucleo). |

---

## Open decision: one USB protocol

Both sides now talk to the app over the same USB port:

| Direction | Owner | Current format |
|---|---|---|
| App → board (commands) | Amy (`serial_conn.c`, `motion_commands.c`) | `STX <ASCII text, ≤31 chars> ETX`, e.g. `STX "SCAN 2 5 9" ETX`. See `app/APP_PROTOCOL.md`. |
| Board → app (replies) | Amy (`serial_conn_reply()`) | Plain text plus `\n`: `OK`, `ERR ...`, `HOMED`, `START <face>`, `END <face>` |
| Board → app (scan data) | Deven (`send_scan_data_to_pc()`) | `STX <rad byte> ETX` (binary) |

Problems as merged:
1. **Two writers on one port.** `serial_conn_reply()` (main thread) and `pc_tx_thread` both call `uart_poll_out()` on `cdc_acm_uart0`. Their bytes can interleave in the middle of a message.
2. **Binary data breaks the framing.** A radiation value of `0x02` or `0x03` looks like STX/ETX to the app.
3. **The app gets two formats**: unframed text lines and binary frames, mixed together.

### Proposal

- **RX (app → board): Amy's parser owns it.** Anything the app needs to send for the data side (your `@` wake/ACK, a rescan trigger, a threshold) becomes an ASCII command in `motion_commands.c` and `APP_PROTOCOL.md`.
- **TX (board → app): Deven's queue owns it.** `pc_tx_q` and `pc_tx_thread` become the only thing that writes to the port. `serial_conn_reply()` sends through `add_pc_tx_msg()` instead of writing directly. `tx_frame.frame` needs to grow from 10 bytes to about 32 to fit replies.
- **All board → app messages are ASCII in STX/ETX**, including data. For example (the fields come from the planned packet in `send_scan_data_to_pc()`):
  ```
  STX "D <face> <x> <y> <z> <rad>" ETX
  ```
  Then the app has one parser for everything, and no byte value can be mistaken for a frame marker. Speed isn't a concern: RadEye data is slow and USB full speed is 12 Mbit/s.
- **Position comes from the motion code.** Add a getter, such as `motion_get_position()`, backed by `stepgen_get_position()`, that your data thread calls. Face comes from the active scan.

Decide with Amy: the data message format above (or a different one) and the field units (steps or mm). Then write it into `app/APP_PROTOCOL.md`.

---

## Next steps

- [ ] Agree on the USB protocol above and update `app/APP_PROTOCOL.md`.
- [ ] Route `serial_conn_reply()` through `add_pc_tx_msg()` (single writer).
- [ ] Switch `send_scan_data_to_pc()` to the agreed ASCII data message and add position and face.
- [ ] Rescan: `rescan()` should ask the motion state machine for a move (the way `SCAN` sets `scan_request`), not drive motors itself. That way the e-stop, limit and homed checks still apply. Then add `rescan_state.c` to the build.
- [ ] Hook up `threshold`: the `SCAN` command already parses it (`main.c` keeps it in `threshold`) but nothing uses it yet.
- [ ] Remove the per-byte `printk` in `pc_tx_thread` / `send_scan_data_to_pc()` once things work. It floods the debug console during a scan.
- [ ] Delete `app/src/mcu_communication.c` once the CAN path is confirmed. It's the old Feather-on-`usart1` / PC-on-`lpuart1` code and isn't built.

## Hardware test before merging to `main`

- [ ] Boot: the debug console shows no `CAN setup failed` warning.
- [ ] JOG, HOME and SCAN behave the same as on `main` (`SKIP_HOMING` is still `1` in `main.c`).
- [ ] With the motor board sending RadEye data, frames arrive at the app.
- [ ] Unplug the CAN cable or power off the motor board: motion still works and nothing hangs.
- [ ] E-stop and limit switches still stop everything with the CAN threads running.

## Building

The `west.yml` in this repo doesn't register Zephyr's `west build` yet. Build from the `zephyrproject` workspace:

```sh
cd ~/gen-fwe/zephyrproject
west build -p -b mainboard ~/gen-fwe/xray-f26/app -- -DBOARD_ROOT=$HOME/gen-fwe/xray-f26
```
