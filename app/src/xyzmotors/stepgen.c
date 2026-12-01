#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/counter.h>
#include "motors.h"
#include "stepgen.h"


#define TIMER_NODE DT_CHILD(DT_NODELABEL(timers6), counter)


static const struct device *timer = DEVICE_DT_GET(TIMER_NODE);

static const struct axis *const axes[3] = { &x_axis, &y_axis, &z_axis };

static struct move               curr_move;           // our OWN copy of the move card
static int                       leader = 0;          // index of the axis with the most steps (alpha wolf)
static const struct axis *volatile move_axis = NULL;  // which axis is moving (single-axis for now)
static volatile uint32_t         move_steps = 0;      // total steps (= leader's steps)
static volatile uint32_t         steps_done = 0;      // steps so far
static volatile bool             move_busy  = false;  // are we moving rn?

static void timer_isr(const struct device *dev, void *user_data) {

    if (!move_busy) {
        return;
    }

    // 1. one step pulse (DRV8462 needs >= 1 us high)
    gpio_pin_set_dt(&move_axis->step, 1);
    k_busy_wait(2);
    gpio_pin_set_dt(&move_axis->step, 0);

    // 2. count em steps
    steps_done += 1;

    // 3. done?
    if (steps_done >= move_steps) {
        counter_stop(timer);        // beat no more
        move_busy = false;          // hey main, we done
    }
}

int stepgen_init(void) {
    if (!device_is_ready(timer)) {
        printk("ERROR! TIMER IS NOT READY\n");
        return -1;
    }
    return 0;
}

int stepgen_start(const struct move *move) {

    if (move_busy) {
        return -1;                  // already moving
    }

    curr_move = *move;              // copy the card into stepgen's own memory

    // this is where we decide the alpha of our pack
    leader = 0;
    for (int i = 0; i < 3; i++) {
        if (curr_move.steps[i] > curr_move.steps[leader]) {
            leader = i;
        }
    }

    // oh no, what if our leader has 0 steps? then nothing moves
    if (curr_move.steps[leader] == 0) {
        return 0;
    }

    // reset for this move
    steps_done = 0;
    move_steps = curr_move.steps[leader];

    // alpha lead us (single-axis for now; Bresenham multi-axis comes next)
    // single axis for now, will incorpate the mulit-axis later.
    move_axis = axes[leader];

    // where should we head to: set all 3 DIR pins, then wait once
    for (int i = 0; i < 3; i++) {
        gpio_pin_set_dt(&axes[i]->dir, curr_move.dir[i]);
    }
    k_busy_wait(5);                 // DIR setup time (datasheet: >= 200 ns)

    // speed: one beat every interval_us
    struct counter_top_cfg top_cfg = {
        .ticks     = counter_us_to_ticks(timer, curr_move.interval_us),
        .callback  = timer_isr,
        .user_data = NULL,
        .flags     = 0,
    };

    // mark busy, THEN start (so the first beat sees busy = true)
    move_busy = true;
    if (counter_set_top_value(timer, &top_cfg) != 0) { move_busy = false; return -1; }
    if (counter_start(timer) != 0)                   { move_busy = false; return -1; }

    return 0;
}

bool stepgen_busy(void) {
    return move_busy;
}


void stepgen_stop(void) {
    counter_stop(timer);            // no more beats
    move_busy = false;              // not moving anymore
}