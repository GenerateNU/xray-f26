#ifndef MOTION_PLANNER_H
#define MOTION_PLANNER_H

#include <stdbool.h>      // bool
#include <stdint.h>       // uint32_t
#include "raster.h"       // struct face (and stepgen.h comes along with it)

/* JOG SPEED PER AXIS (interval between steps, written for 1/4 step, same real speed in full step) */
#define JOG_INTERVAL_X_US STEP_US(1000)   // X: ~78.5 mm/s
#define JOG_INTERVAL_Y_US STEP_US(500)    // Y: ~157 mm/s
#define JOG_INTERVAL_Z_US STEP_US(500)    // Z: ~6.7 mm/s (30:1 gearbox)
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
void motion_planner_mark_homed(uint8_t axis_mask); // home_all() succeeded for these axes (BIT(0)=X ...): soft limits on for them
void motion_planner_clear_homed(void);       // homing started / zero lost: soft limits off
bool motion_planner_soft_limits_active(void);// homed AND no power cycle since


/* scan coordinates: steps from home, + = AWAY from the switch (whatever LIMIT_TOWARD_DIR is) */
int32_t motion_planner_get_coord(enum axis_id a);
void    motion_planner_set_coord(enum axis_id a, int32_t coord);

/* after a limit hit: move axis `a` `mm` AWAY from its switch (slow) and wait for it.
   0 = done, not 0 = couldn't run / got stopped (STOP, e-stop, power off) */
int  motion_planner_nudge_away(enum axis_id a, float mm);

#endif