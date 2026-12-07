#ifndef MOTION_PLANNER_H
#define MOTION_PLANNER_H

#include <stdbool.h>      // bool
#include <stdint.h>       // uint32_t
#include "raster.h"       // struct face (and stepgen.h comes along with it)

#define JOG_INTERVAL_US   1000
#define JOG_MAX_STEPS     8000

int  motion_planner_init(void);
int  motion_planner_jog(enum axis_id axis, int dir, uint32_t steps);
int  motion_planner_scan(const struct face *face);
bool motion_planner_busy(void);
void motion_planner_stop(void);
int  motion_planner_move_and_wait(const struct move *move);
void motion_planner_clear_stop(void);        // homing: forget an old STOP before starting
bool motion_planner_stop_requested(void);    // was STOP/PAUSE/CANCEL sent?
void motion_planner_idle_tick(void);         // call every main loop: releases motors after IDLE_RELEASE_MS still

#endif