#include <zephyr/kernel.h>
#include <errno.h>

#include "motion_planner.h"
#include "stepgen.h"
#include "motors.h"

#define FULL_STEPS_PER_REV  200          // 1.8° motor
#define MICROSTEPS          4            // 1/4 microstepping
#define PI_F                3.14159265f

#define XY_PINION_MM        20.0f        
#define Z_PINION_MM         25.4f        
#define Z_GEAR_RATIO        30.0f        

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

    // 4. one move at a time. the app has to wait (or send STOP)
    if (stepgen_busy()) {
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


bool motion_planner_busy(void) {
    return stepgen_busy();
}


void motion_planner_stop(void) {
    stepgen_stop();
}
