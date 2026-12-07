#ifndef MOTORS_H
#define MOTORS_H

#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/spi.h>

/* what is in each axis */
struct axis {
    const char *name;
    struct gpio_dt_spec step;
    struct gpio_dt_spec dir;
    struct gpio_dt_spec ena;
    struct gpio_dt_spec sleep;
    struct gpio_dt_spec nfault;
    struct gpio_dt_spec limit;
    struct spi_dt_spec  spi;     /* SPI type, not GPIO! */
};


/* THE TRIPLE DIPPER  */
extern const struct axis x_axis;
extern const struct axis y_axis;
extern const struct axis z_axis;

int axis_setup(const struct axis *axis);

int motor_power(void);

int axis_enable(const struct axis *axis);

int axis_move(const struct axis *axis, int steps, int dir, uint32_t step_interval_us);

void safe_trigger(void);              // all motors off (also clears motors_powered)

int  power_up(void);                  // motor power + enable X, Y, Z (paced). 0 = all on
bool motors_powered(void);            // true between a good power_up() and the next safe_trigger()
bool motors_hw_ok(void);              // live pins: e-stop released AND power latch armed

int  motors_wake(void);               // ENA high on any released axis (before a move). 0 = ready
void motors_rest(void);               // ENA low on axes allowed to release when idle (not Z)

#endif