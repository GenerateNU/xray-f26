#ifndef MOTION_PLANNER_H
#define MOTION_PLANNER_H

#include <stdbool.h>      // bool
#include <stdint.h>       // uint32_t
#include "raster.h"       // struct face (and stepgen.h comes along with it)

#define JOG_INTERVAL_US   STEP_US(500)    // same speed in both step modes (~157 mm/s X/Y, ~6.7 mm/s Z)
#define JOG_MAX_STEPS     STEPS(8000)      // same max distance (~628 mm X/Y)

int  motion_planner_init(void);
int  motion_planner_jog(enum axis_id axis, int dir, uint32_t steps);
int  motion_planner_scan(const struct face *face);
bool motion_planner_busy(void);
void motion_planner_stop(void);
int  motion_planner_move_and_wait(const struct move *move);
void motion_planner_clear_stop(void);        // homing: forget an old STOP before starting
bool motion_planner_stop_requested(void);    // was STOP/PAUSE/CANCEL sent?
void motion_planner_idle_tick(void);         // call every main loop: releases motors after IDLE_RELEASE_MS still

/* homed zero + soft limits (see check_move in motion_planner.c) */
void motion_planner_mark_homed(void);        // home_all() succeeded: zero is real, soft limits on
void motion_planner_clear_homed(void);       // homing started / zero lost: soft limits off
bool motion_planner_soft_limits_active(void);// homed AND no power cycle since

#endif