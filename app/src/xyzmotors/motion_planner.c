#include <zephyr/kernel.h>
#include <errno.h>

#include "motion_planner.h"
#include "motion_commands.h"
#include "motors.h"
#include "raster.h"
#include "motor_limit.h"


#define MAX_SCAN_MOVES 128


static volatile bool stop_requested = false;
static volatile bool scanning = false;


int motion_planner_init(void) {
    return stepgen_init();
}


int motion_planner_jog(enum axis_id axis, int dir, uint32_t steps) {

    // 1. is it a real axis?
    if (axis < 0 || axis >= AXIS_COUNT) {
        return -EINVAL;
    }

    // 2. direction is 0 or 1, nothing else
    if (dir != 0 && dir != 1) {
        return -EINVAL;
    }

    // 3. no zero-step jogs, and no 23-day jogs either
    if (steps == 0 || steps > JOG_MAX_STEPS) {
        return -EINVAL;
    }

    // 4. one move at a time (and no jogging mid-scan). the app has to wait (or send STOP)
    if (motion_planner_busy()) {                                  // FIX 3: was stepgen_busy()
        return -EBUSY;
    }

    // build the move card: only this axis gets steps, the other two stay 0
    struct move move = { 0 };
    move.steps[axis] = steps;
    move.dir[axis]   = dir;
    move.interval_us = JOG_INTERVAL_US;

    // hand it to stepgen. this returns right away, the timer ISR does the stepping
    return stepgen_start(&move);
}


static int run_move_and_wait(const struct move *move) {

    if (stop_requested) {
        return -1;                  // already told to stop → don't start
    }

    if (stepgen_start(move) != 0) {
        return -1;                  // couldn't start
    }

    while (stepgen_busy()) {        // while the motor is still moving…
        handle_app_command();       // …keep listening, so STOP works mid-scan
        k_msleep(1);
    }

    // TODO: also return -1 on limit_any_hit() (see TODO in motor_limit.c), otherwise a limit hit mid-scan is ignored
    return stop_requested ? -1 : 0; // stopped, or finished?
}


int motion_planner_scan(const struct face *face) {
    static struct move plan[MAX_SCAN_MOVES];

    int n = raster_build(face, plan, MAX_SCAN_MOVES);
    if (n < 0) {
        return -1;                  // (not scanning yet, nothing to clear)
    }

    stop_requested = false;
    scanning = true;                // FIX 1: the scan starts

    for (int i = 0; i < n; i++) {
        if (run_move_and_wait(&plan[i]) != 0) {
            scanning = false;       // leaving early: clear it!
            return -1;
        }
    }

    scanning = false;               // done: clear it
    return 0;
}


bool motion_planner_busy(void) {    // FIX 2: only ONE of these now
    return stepgen_busy() || scanning;
}


void motion_planner_stop(void) {
    stop_requested = true;          // there has been a stop requested
    stepgen_stop();
}

/* for homing: run ONE move and wait. returns -1 if it got stopped (e.g. a limit fired) */
int motion_planner_move_and_wait(const struct move *move) {
    stop_requested = false;          // fresh: an old STOP shouldn't block homing
    return run_move_and_wait(move);
}