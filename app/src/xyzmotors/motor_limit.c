#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include "motors.h"
#include "stepgen.h"
#include "motor_limit.h"
#include "motion_planner.h"    

#define USER_NODE DT_PATH(zephyr_user)


static const struct axis *const axes[AXIS_COUNT] = { &x_axis, &y_axis, &z_axis };

static const struct gpio_dt_spec estop_pin = GPIO_DT_SPEC_GET(USER_NODE, estop_pin_gpios);

static volatile bool limit_hit[AXIS_COUNT] = { false, false, false };
static struct gpio_callback limit_cb[AXIS_COUNT];     // one callback "ticket" per switch

/*
    TODO (limit ISR):
    1. DONE: run_move_and_wait() now returns -1 on limit_any_hit(), so a limit
       mid-scan ends the scan and main sends ERR LIMIT.
       (homing is fine with that, it checks limit_is_hit() itself)
    2. homing leaves each axis sitting ON its switch. face 1 row 2 sweeps back to X = 0,
       so the X switch fires every scan (cuts the Y step-over short, row 3 lands wrong).
       fix: after homing, move off the switch to the face's start corner (soft zero),
       so sweeps never touch the switch.
    3. the ~0.5 s switch filter = the axis keeps moving ~0.5 s past the trigger point
       before this ISR runs. check that's OK for overtravel (esp. at scan speed).
*/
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

/* ======================= E-STOP ======================= */



static struct gpio_callback estop_cb;
static volatile bool estop_hit = false;

static void estop_isr(const struct device *dev, struct gpio_callback *cb, uint32_t pins) {
    // safe_trigger() turning MOTION_EN off ALSO pulls ESTOP_STATUS low (no permission = "not OK").
    // that's our own shutdown, not the button: ignore it. safe_trigger() clears "powered"
    // BEFORE it drops MOTION_EN, so this check catches it. (power_up re-checks the pins itself.)
    if (!motors_powered()) {
        return;
    }
    motion_planner_stop();                  // stop pulsing + end any scan
    estop_hit = true;        // tell main
}

int estop_init(void) {
    if (!gpio_is_ready_dt(&estop_pin)) {
        return -1;
    }
    gpio_pin_configure_dt(&estop_pin, GPIO_INPUT);
    gpio_pin_interrupt_configure_dt(&estop_pin, GPIO_INT_EDGE_TO_INACTIVE);   // OK (high) → e-stopped (low)
    gpio_init_callback(&estop_cb, estop_isr, BIT(estop_pin.pin));
    gpio_add_callback(estop_pin.port, &estop_cb);
    return 0;
}

bool estop_triggered(void) { return estop_hit; }
void estop_clear(void)     { estop_hit = false; }