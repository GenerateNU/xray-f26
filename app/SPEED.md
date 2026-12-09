# SPEED: step interval vs RPM vs speed

How many motor RPM and how much carriage speed you get from a given step interval
(`interval_us` = microseconds between step pulses), in both step modes.

Step mode is set by `FULL_STEP` in `src/xyzmotors/stepgen.h`:

| mode | `FULL_STEP` | steps / motor rev | X/Y steps/mm | Z steps/mm |
|---|---|---|---|---|
| 1/4 microstepping | `0` | 800 | 12.73 | 300.8 |
| full step | `1` | 200 | 3.18 | 75.2 |

## Formulas

```
steps/s       = 1,000,000 / interval_us
motor RPM     = steps/s * 60 / steps_per_rev        (steps_per_rev = 200 * MICROSTEPS)
X/Y mm/s      = motor rev/s * (pi * 20 mm)          (20 mm pinion -> 62.83 mm per rev)
Z mm/s        = motor rev/s * (pi * 25.4 mm) / 30   (25.4 mm pinion, 30:1 gearbox -> 2.66 mm per motor rev)
```

Quick rule: **1/4 step RPM = 75,000 / interval_us**, **full step RPM = 300,000 / interval_us**.

## Table

Speeds for the same `interval_us` in each mode. Full step moves 4x as far per pulse, so
at the same interval it's 4x faster.

| interval_us | steps/s | 1/4 RPM | 1/4 X/Y mm/s | 1/4 Z mm/s | full RPM | full X/Y mm/s | full Z mm/s |
|---:|---:|---:|---:|---:|---:|---:|---:|
| 250 | 4000 | 300.0 | 314.2 | 13.30 | 1200.0 | 1256.6 | 53.20 |
| 266 | 3759 | 282.0 | 295.3 | 12.50 | 1127.8 | 1181.0 | 50.00 |
| 500 | 2000 | 150.0 | 157.1 | 6.65 | 600.0 | 628.3 | 26.60 |
| 830 | 1205 | 90.4 | 94.6 | 4.01 | 361.4 | 378.5 | 16.02 |
| 1000 | 1000 | 75.0 | 78.5 | 3.32 | 300.0 | 314.2 | 13.30 |
| 1660 | 602 | 45.2 | 47.3 | 2.00 | 180.7 | 189.3 | 8.01 |
| 2000 | 500 | 37.5 | 39.3 | 1.66 | 150.0 | 157.1 | 6.65 |
| 3142 | 318 | 23.9 | 25.0 | 1.06 | 95.5 | 100.0 | 4.23 |
| 6284 | 159 | 11.9 | 12.5 | 0.53 | 47.7 | 50.0 | 2.12 |
| 19600 | 51 | 3.8 | 4.0 | 0.17 | 15.3 | 16.0 | 0.68 |
| 39200 | 26 | 1.9 | 2.0 | 0.08 | 7.7 | 8.0 | 0.34 |

The full-step speeds at short intervals are just what the formulas give. The motors
probably can't actually reach them without stalling.

## Where these intervals are used in the code

The values in the code are written for 1/4 microstepping and wrapped in `STEP_US()`.
In full step, `STEP_US()` multiplies them by 4, so the real speed stays the same as in
the 1/4 columns.

| interval_us (1/4 step) | used for | speed | file |
|---:|---|---|---|
| 266 | Z travel moves | 12.5 mm/s Z | `motion_planner.c` (`travel_us`) |
| 1000 | jogging X | 78.5 mm/s X | `motion_planner.h` (`JOG_INTERVAL_X_US`) |
| 500 | jogging Y, Z | 157.1 mm/s Y, 6.65 mm/s Z | `motion_planner.h` (`JOG_INTERVAL_Y_US`, `JOG_INTERVAL_Z_US`) |
| 500 | raster row step, face 1 (Y) | 157.1 mm/s Y | `raster.c` (`face_table`) |
| 830 / 1660 | Z homing approach / slow | 4.01 / 2.00 mm/s Z | `homing.c` |
| 1000 | raster row step, faces 2-5 (Z) | 3.32 mm/s Z | `raster.c` (`face_table`) |
| 3142 | raster sweep, all faces (X or Y) | 25.0 mm/s X/Y | `raster.c` (`face_table`) |
| 6284 | X/Y travel moves | 12.5 mm/s X/Y | `motion_planner.c` (`travel_us`) |
| 19600 / 39200 | X/Y homing approach / slow | 4.0 / 2.0 mm/s X/Y | `homing.c` |

Speeds above are the 1/4-step column (the real speed in both modes, since `STEP_US()` compensates).

## Acceleration ramp

> **Currently commented out** in `stepgen.c` (every move runs at its set speed from the first step). Un-comment the 3 `RAMP` blocks there to turn it back on.

A stepper can't jump from standstill straight to a fast speed; it stalls or buzzes. So any move
faster than its axis's **start speed** ramps up from the start speed, cruises, and ramps back down
(`ramp_cfg` in `stepgen.c`, math in `ramp.h`, host test in `testing/ramp_test.c`).
Moves at the start speed or slower (homing, X/Y sweeps at 3142 us, X/Y travel) run flat, as before.
Limit-switch / e-stop / STOP / PAUSE still stop instantly (no ramp down).

| axis | start interval (1/4 step) | start speed | accel | time to reach jog speed |
|---|---:|---:|---:|---:|
| X / Y | 2000 us | 39 mm/s | 5000 steps/s² (~390 mm/s²) | ~0.3 s to 157 mm/s |
| Z | 2000 us | 1.7 mm/s | 10000 steps/s² (~33 mm/s²) | ~0.35 s to 12.5 mm/s |

Tuning on the gantry: stalls while speeding up → lower `accel`; stalls on the very first steps →
raise `start_us`. If it runs clean, raise `accel` first, then try shorter intervals for jog/travel.
Run current is per axis now (`X_/Y_/Z_TRQ_DAC` in `motors.c`); more current = more torque at speed.
