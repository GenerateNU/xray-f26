
#include <zephyr/kernel.h>          // k_msleep, printk
#include <zephyr/drivers/gpio.h>    // gpio_pin_get_dt
#include "motors.h"                 // x_axis, y_axis, z_axis
#include "stepgen.h"                // stepgen_set_position
#include "motion_planner.h"         // motion_planner_move_and_wait
#include "motor_limit.h"                 // limit_clear, limit_is_hit
#include "homing.h"                 // its own header

static const struct axis *const axes[AXIS_COUNT] = { &x_axis, &y_axis, &z_axis };
#define HOME_SETTLE_MS 600      // wait for the switch's ~0.5 s filter to "let go"

struct home_cfg {
    int      toward_dir;        // DIR value that moves TOWARD the switch (TODO: ask Zach!)
    uint32_t approach_us;       // 1st approach speed
    uint32_t slow_us;           // 2nd approach speed (slower = more precise)
    uint32_t backoff_steps;     // how far to back off (~10 mm)
    uint32_t max_steps;         // give up if the switch never fires (~axis length + margin)
};

static const struct home_cfg home_cfg[AXIS_COUNT] = {
    [AXIS_X] = { .toward_dir = 0, .approach_us = 19600, .slow_us = 39200,
                 .backoff_steps = 127,  .max_steps = 32000  },   // ~4 mm/s, then ~2 mm/s
    [AXIS_Y] = { .toward_dir = 0, .approach_us = 19600, .slow_us = 39200,
                 .backoff_steps = 127,  .max_steps = 32000  },
    [AXIS_Z] = { .toward_dir = 0, .approach_us = 830,   .slow_us = 1660,
                 .backoff_steps = 3008, .max_steps = 450000 },
};

//move one axis, and then wait. 
static int home_move(enum axis_id axis, int dir, uint32_t steps, uint32_t interval_us) {
    struct move m = { 0 };
    m.steps[axis]  = steps;
    m.dir[axis]    = dir;
    m.interval_us  = interval_us;
    return motion_planner_move_and_wait(&m);    // -1 if it got stopped (e.g. the switch fired)
}

int home_axis(enum axis_id axis) {
    const struct home_cfg *c = &home_cfg[axis];
    int away = !c->toward_dir;                         // the opposite direction

    // already on the switch? back off first
    if (gpio_pin_get_dt(&axes[axis]->limit) == 1) {    // 1 = "active" = pressed
        home_move(axis, away, c->backoff_steps, c->slow_us);
        k_msleep(HOME_SETTLE_MS);
    }

    // APPROACH
    limit_clear(axis);
    home_move(axis, c->toward_dir, c->max_steps, c->approach_us);
    if (!limit_is_hit(axis)) {
        printk("ERROR! axis %d homing timeout (approach)\n", axis);
        return -1;
    }

    // BACK OFF + let the filter release
    home_move(axis, away, c->backoff_steps, c->slow_us);
    k_msleep(HOME_SETTLE_MS);

    // SLOW APPROACH (should hit within ~2x the back-off)
    limit_clear(axis);
    home_move(axis, c->toward_dir, c->backoff_steps * 2, c->slow_us);
    if (!limit_is_hit(axis)) {
        printk("ERROR! axis %d homing timeout (slow)\n", axis);
        return -1;
    }

    // ZERO
    stepgen_set_position(axis, 0);
    limit_clear(axis);                               // so the first scan doesn't think a limit fired!
    return 0;
}