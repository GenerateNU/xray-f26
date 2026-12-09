#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/counter.h>
#include <stdint.h>
#include "motors.h"
#include "stepgen.h"
#include "ramp.h"


#define TIMER_NODE DT_CHILD(DT_NODELABEL(timers6), counter)

#define STEPGEN_MIN_INTERVAL_US 20
#define STEPGEN_MAX_INTERVAL_US 65535

/* ======================= ACCELERATION (see ramp.h): COMMENTED OUT =======================
   RAMP IS OFF RIGHT NOW: every move runs at its interval_us from the first step to the last
   (no speed-up / slow-down). to turn it back on, un-comment the 3 marked RAMP blocks:
   ramp_cfg + ramp below, the ramp_next() block in timer_isr, and ramp_init() in stepgen_start.

   per axis: the speed it can START at with no ramp, and how hard it may accelerate.
   a move faster than start_us ramps up from start_us and back down to it at the end.
   a move at start_us or slower (homing, X/Y sweeps) runs at its speed the whole way, like before.
   the LEADER axis (most steps) picks the ramp.
   written for 1/4 step, wrapped in STEP_US()/STEPS() so mm/s and mm/s^2 match in full step.
   TUNE ON THE GANTRY: stalls when speeding up -> lower accel. stalls on the first step -> raise start_us */
struct ramp_cfg {
    uint32_t start_us;      // start / end interval (1/4 step: 2000 us = 500 steps/s)
    uint32_t accel;         // steps/s^2
};

/* RAMP (commented out)
static const struct ramp_cfg ramp_cfg[3] = {
    [AXIS_X] = { .start_us = STEP_US(2000), .accel = STEPS(5000)  },  // starts ~39 mm/s, ~390 mm/s^2
    [AXIS_Y] = { .start_us = STEP_US(2000), .accel = STEPS(5000)  },  //   jog (157 mm/s) reached in ~0.3 s
    [AXIS_Z] = { .start_us = STEP_US(2000), .accel = STEPS(10000) },  // starts ~1.7 mm/s, ~33 mm/s^2
};                                                                     //   Z travel (12.5 mm/s) in ~0.35 s

static struct ramp ramp;                              // the current move's ramp (ISR owns it while busy)
*/


static const struct device *timer = DEVICE_DT_GET(TIMER_NODE);

/* timer ticks per us (1 at our 1 MHz prescaler), worked out once in stepgen_init.
   0 = the timer isn't a whole number of MHz: fall back to counter_us_to_ticks (slow 64-bit math) */
static uint32_t ticks_per_us = 0;

static uint32_t us_to_ticks(uint32_t us) {
    return ticks_per_us ? us * ticks_per_us : counter_us_to_ticks(timer, us);
}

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
        return;
    }

    /* RAMP (commented out)
    // speed up / slow down: new interval for the NEXT beat.
    // DONT_RESET: we're right after the rollover, so the counter just keeps counting to the new top
    if (ramp_next(&ramp, leader_steps - beats_done)) {
        struct counter_top_cfg top_cfg = {
            .ticks     = us_to_ticks(ramp_interval_us(&ramp)),
            .callback  = timer_isr,
            .user_data = NULL,
            .flags     = COUNTER_TOP_CFG_DONT_RESET | COUNTER_TOP_CFG_RESET_WHEN_LATE,
        };
        counter_set_top_value(timer, &top_cfg);
    }
    */
}

int stepgen_init(void) {
    if (!device_is_ready(timer)) {
        printk("ERROR! TIMER IS NOT READY\n");
        return -1;
    }
    uint32_t hz = counter_get_frequency(timer);
    ticks_per_us = (hz % 1000000u == 0) ? hz / 1000000u : 0;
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

    // speed: one beat every interval_us, the whole move (RAMP commented out)
    // RAMP (commented out): ramp_init(&ramp, curr_move.interval_us, ramp_cfg[leader].start_us, ramp_cfg[leader].accel);

    struct counter_top_cfg top_cfg = {
        .ticks     = us_to_ticks(curr_move.interval_us),   // RAMP: was us_to_ticks(ramp_interval_us(&ramp))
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
int32_t stepgen_get_position(int axis_index) {
    return pos[axis_index];
}

// set dat position!
// just for ref: stepgen_set_position(2, 0) = z axis @ home
void stepgen_set_position(int axis_index, int32_t value) {
    pos[axis_index] = value;
}