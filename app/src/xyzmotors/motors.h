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

int  power_up(void);                  // motor power + configure/check X, Y, Z (paced). coils stay OFF. 0 = ok, else POWER_ERR_*

/* why power_up() / motor_power() failed (all negative, so "!= 0" checks still work) */
#define POWER_ERR_ESTOP   -2            // e-stop pressed (or not connected), checked live on the pin
#define POWER_ERR_ARM     -3            // the motor power latch didn't turn on (motor supply off?)
#define POWER_ERR_DRIVER  -4            // a driver didn't configure / reported a fault
bool motors_powered(void);            // true between a good power_up() and the next safe_trigger()
uint32_t motors_power_id(void);       // changes on every good power_up() (0 = never powered)
bool motors_hw_ok(void);              // live pins: e-stop released AND power latch armed

int  motors_wake(uint8_t axis_mask);  // ENA high on just these axes (BIT(0)=X, BIT(1)=Y, BIT(2)=Z). 0 = ready
void motors_rest_axis(int axis_index);// ENA low on one axis, if it may be released (not Z)
void motors_rest(void);               // ENA low on every axis allowed to release (not Z)

#endif