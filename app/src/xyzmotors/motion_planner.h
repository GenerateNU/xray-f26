#ifndef MOTION_PLANNER_H
#define MOTION_PLANNER_H

#include <stdbool.h>
#include <stdint.h>

#include "motors.h"
#include "stepgen.h"
#include "raster.h"

/*
    MOTION PLANNER: sits between the commands and stepgen.

        motion_commands  -->  motion_planner  -->  stepgen  -->  STEP pins
        ("JOG X 1 400")      (checks + builds     (timer ISR
                               a struct move)       pulses)

    commands never touch stepgen directly. everything goes through here,
    so the safety checks live in ONE place.
*/


struct face{
    enum axis_id sweep_axis;
    enum axis_id step_axis;
    int32_t sweep_steps;
    int32_t row_spacing;
    int32_t rows;  
    int start_dir;
    int step_dir;
    uint32_t sweep_interval_us;
    uint32_t step_interval_us;
};

/* jog limits */
#define JOG_INTERVAL_US   1000      // 1 ms between steps (same speed as the old blocking jog)
#define JOG_MAX_STEPS     8000      // 10 revs @ 1/4 microstepping (200 * 4 * 10) per command

int  motion_planner_init(void);

/* single-axis jog. returns 0 if the move STARTED (it runs in the background),
   -EINVAL for bad args, -EBUSY if a move is already running. */
int  motion_planner_jog(enum axis_id axis, int dir, uint32_t steps);

bool motion_planner_busy(void);
void motion_planner_stop(void);
int raster_build(const struct face *f, struct move *out, int max_moves);

#endif
