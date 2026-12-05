#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/counter.h>
#include <stdint.h>
#include "motors.h"
#include "stepgen.h"


#define TIMER_NODE DT_CHILD(DT_NODELABEL(timers6), counter)

#define STEPGEN_MIN_INTERVAL_US 20
#define STEPGEN_MAX_INTERVAL_US 65535


static const struct device *timer = DEVICE_DT_GET(TIMER_NODE);

// this means that the axis position is: { 0, 1, 2 } = { X, Y, Z }
static const struct axis *const axes[3] = { &x_axis, &y_axis, &z_axis };

static struct move               curr_move;           // our OWN copy of the move card
static int                       leader = 0;          // index of the axis with the most steps (alpha wolf)
static volatile uint32_t         leader_steps = 0;      // total steps (= leader's steps)
static volatile uint32_t         beats_done = 0;      // steps so far
static volatile bool             move_busy  = false;  // are we moving rn?
static uint32_t                  jar[3];
static volatile int32_t          pos[3] = {0, 0, 0}; // current position in microsteps (for each axis)



static void timer_isr(const struct device *dev, void *user_data) {

    if (!move_busy) {
        return;
    }

    bool stepgen[3] = { false, false, false }; // which lucky winner would be stepping on this beat?

    // 1. Brehenham impl: pull STEP high 
    for (int i = 0; i < 3; i++) {
        jar[i] += curr_move.steps[i];
        if (jar[i] >= leader_steps) {
            jar[i] -= leader_steps;
            stepgen[i] = true;
            pos[i] += curr_move.dir[i] ? 1 : -1;
            gpio_pin_set_dt(&axes[i]->step, 1);
        }
    }

    k_busy_wait(2); // hold them high

    // pull STEP LOW.
    for (int i = 0; i < 3; i++) {
        if (stepgen[i]) {
            gpio_pin_set_dt(&axes[i]->step, 0);
        }
    }

    // beauty and the beat
    // count the beats and see if we are done
    beats_done += 1;
    if (beats_done >= leader_steps) {
        counter_stop(timer);            // no more beats
        move_busy = false;              // move. stop. done.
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

    // interval 0 = timer fires nonstop = ISR storm = MCU locked up.
    // TIM6 is 16-bit @ 1 MHz, so anything over 65535 us wraps around.
    if (move->interval_us < STEPGEN_MIN_INTERVAL_US || move->interval_us > STEPGEN_MAX_INTERVAL_US) {
        return -1;
    }

    curr_move = *move;             // copy the card into stepgen's own memory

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
    for(int i = 0; i < 3; i++) {
        jar[i] = 0;
    }
    beats_done = 0;
    leader_steps = curr_move.steps[leader];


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

// get dat position!
int32_t step_gen_get_pos(int axis_position) {
    return pos[axis_position];
}

// set dat position!
// just for ref: if its like step_gen_set_pos(2, 0) it would be z axis @ home
void step_gen_set_pos(int axis_position, int32_t new_pos) {
    pos[axis_position] = new_pos;
}

/* TODO: real position tracking (position[] array + count in the ISR). placeholder for now */
int32_t stepgen_get_position(int axis_index) {
    (void)axis_index;
    return 0;
}

void stepgen_set_position(int axis_index, int32_t value) {
    (void)axis_index;
    (void)value;
}