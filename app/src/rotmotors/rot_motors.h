#ifndef ROT_MOTORS_H
#define ROT_MOTORS_H

#include <stdbool.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/spi.h>

/* limit switches: 0 = NOT connected (ignored), 1 = connected (used for homing + safety) */
#define ROT_USE_LIMIT_SWITCHES  0

/*
    everything about one rotational motor. EACH motor has its own stepping mode,
    current, speed and direction (set in rot_motors.c, r1_axis / r2_axis).
*/
struct rot_axis {
    const char *name;
    struct gpio_dt_spec step;
    struct gpio_dt_spec dir;
    struct gpio_dt_spec ena;
    struct gpio_dt_spec sleep;
    struct gpio_dt_spec nfault;
    struct gpio_dt_spec limit;
    struct spi_dt_spec  spi;     /* SPI type, not GPIO! */
    uint8_t trq_dac;             /* current dial (0-255), moving AND holding */
    uint8_t step_mode;           /* DRV8462 CTRL2 value: 0x01 full step 71%, 0x03 1/2, 0x04 1/4 */
    int microsteps;              /* pulses per full step for that mode: 1, 2 or 4 */
    uint32_t fullstep_us;        /* speed: microseconds per FULL step (20000 = 15 RPM) */
    bool invert;                 /* true = flip DIR, if the motor turns the wrong way */
    int home_dir;                /* which way to creep to find the limit switch: -1 or +1 */
};

/* how a move ended */
enum rot_move_result {
    ROT_MOVE_OK,
    ROT_MOVE_LIMIT,              /* a limit switch was hit */
    ROT_MOVE_FAULT,              /* the driver reported nFAULT */
    ROT_MOVE_ESTOP,              /* e-stop: the Main Board disarmed the motors */
};

/* true while e-stopped (set by armed.c / the CAN ESTOP message). Moves stop, enabling is refused */
extern volatile bool rot_estop;

/* the two rotational motors on the Motor Board */
extern const struct rot_axis r1_axis;   /* tilt */
extern const struct rot_axis r2_axis;   /* pan */

/* pins ready (outputs off, asleep) */
int rot_axis_setup(const struct rot_axis *axis);

/* wake up + send all driver settings over SPI + outputs on */
int rot_axis_enable(const struct rot_axis *axis);

/* ENABLE pin LOW: outputs off, the motor stops holding its position */
void rot_axis_disable(const struct rot_axis *axis);

/* outputs off + driver asleep (lowest power) */
void rot_axis_sleep(const struct rot_axis *axis);

/* true if the driver says FAULT */
bool rot_axis_fault(const struct rot_axis *axis);

/*
    move this many PULSES (dir = 1 or 0) with the speed ramp.
    step_interval_us = cruise time per pulse. *moved = pulses really taken.
*/
enum rot_move_result rot_axis_move(const struct rot_axis *axis, int steps, int dir,
                                   uint32_t step_interval_us, int *moved);

/* move by this many degrees (+ one way, - the other) at this motor's own speed */
enum rot_move_result rot_axis_move_deg(const struct rot_axis *axis, double degrees,
                                       double *moved_deg);

/* creep toward the limit switch, back off a little: that's position 0. 0 = ok, -1 = failed */
int rot_axis_home(const struct rot_axis *axis);

/* change the current / stepping mode while running (used by the test files) */
int rot_axis_set_current(const struct rot_axis *axis, uint8_t trq_dac);
int rot_axis_set_step_mode(const struct rot_axis *axis, uint8_t mode);

#endif
