#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include "motors.h"
#include "stepgen.h"
#include "motor_limit.h"

static const struct axis *const axes[AXIS_COUNT] = { &x_axis, &y_axis, &z_axis };

static volatile bool limit_hit[AXIS_COUNT] = { false, false, false };
static struct gpio_callback limit_cb[AXIS_COUNT];     // one callback "ticket" per switch

/* runs the instant a switch reports "pressed" (after its ~0.5 s filter) */
static void limit_isr(const struct device *dev, struct gpio_callback *cb, uint32_t pins) {
    for (int i = 0; i < AXIS_COUNT; i++) {
        // which switch was it? same port AND same pin
        if (dev == axes[i]->limit.port && (pins & BIT(axes[i]->limit.pin))) {
            limit_hit[i] = true;                    
        }
    }
    stepgen_stop();                                          
}

int limits_init(void) {
    for (int i = 0; i < AXIS_COUNT; i++) {
        const struct gpio_dt_spec *sw = &axes[i]->limit;

        gpio_pin_configure_dt(sw, GPIO_INPUT);
        gpio_pin_interrupt_configure_dt(sw, GPIO_INT_EDGE_TO_ACTIVE);   // fire on "pressed"
        gpio_init_callback(&limit_cb[i], limit_isr, BIT(sw->pin));
        gpio_add_callback(sw->port, &limit_cb[i]);
    }
    return 0;
}

bool limit_is_hit(enum axis_id axis) { return limit_hit[axis]; }
void limit_clear(enum axis_id axis)  { limit_hit[axis] = false; }

bool limit_any_hit(void) {
    return limit_hit[AXIS_X] || limit_hit[AXIS_Y] || limit_hit[AXIS_Z];
}