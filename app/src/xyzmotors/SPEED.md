# Step Interval vs. RPM

The current setup is full-step (`MICROSTEPS 1` in `motors.c`), so the motor takes 200 steps per revolution.

In `axis_move()`, `interval_us` is the whole step period: half the time the pin is high, half the time it is low.

**RPM = 60,000,000 / (interval_us × 200) = 300,000 / interval_us**

| interval_us | steps/s | RPM | Notes |
|---|---|---|---|
| 10 | 100,000 | 30,000 | `MIN_STEP_INTERVAL_US`, the code's lower limit. The motor can't actually turn this fast. |
| 100 | 10,000 | 3,000 | Likely to stall |
| 200 | 5,000 | 1,500 | |
| 300 | 3,333 | 1,000 | |
| 500 | 2,000 | 600 | |
| 750 | 1,333 | 400 | |
| 1000 | 1,000 | 300 | |
| 1500 | 667 | 200 | |
| **2000** | **500** | **150** | **Current jog value (`jog_commands.c`)** |
| 2500 | 400 | 120 | |
| 3000 | 333 | 100 | |
| 5000 | 200 | 60 | 1 rev/s |
| 10000 | 100 | 30 | |
| 20000 | 50 | 15 | |

## Caveats

- **Microstepping:** if you go back to `MICROSTEPS 4`, divide every RPM by 4. For example, 2000 µs would give 37.5 RPM. The general formula is:

  `RPM = 60,000,000 / (interval_us × 200 × MICROSTEPS)`

- **Real speed is a little slower:** the GPIO calls and loop add a few µs to each step, which matters most at short intervals.
- **No acceleration ramp:** a stepper started cold usually stalls somewhere above a few hundred RPM, depending on load and supply voltage.
