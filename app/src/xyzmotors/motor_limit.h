#ifndef MOTOR_LIMIT_H
#define MOTOR_LIMIT_H

#include <stdbool.h>
#include <stdint.h>
#include "stepgen.h"          // for enum axis_id

/* which DIR value moves each axis TOWARD its limit switch (= the home end).
   TODO (confirm on the gantry): JOG each axis "dir 0" ~100 steps, hand on the e-stop,
   and check it moves toward its switch. homing + the "pressed switch" check use these */
#define LIMIT_TOWARD_DIR_X  0
#define LIMIT_TOWARD_DIR_Y  0
#define LIMIT_TOWARD_DIR_Z  0

int  limits_init(void);                    // set up the 3 limit switch interrupts (call after axis_setup)
bool limit_is_hit(enum axis_id axis);      // did THIS axis's switch fire? (flag from the ISR)
void limit_clear(enum axis_id axis);       // reset one axis's flag
bool limit_any_hit(void);                  // did ANY switch fire? (for the scan)

bool limit_is_pressed(enum axis_id axis);  // is the switch pressed RIGHT NOW? (live pin, after its ~0.5 s filter)
int  limit_toward_dir(enum axis_id axis);  // DIR value that moves this axis toward its switch

/* SOFT LIMITS: how far each axis may go from its homed zero, in steps.
   0 = length unknown: no soft max on that axis (see AXIS_TRAVEL_MM in motor_limit.c) */
int32_t limit_soft_max(enum axis_id axis);

int  estop_init(void);                     // call AFTER motor_power() succeeds
bool estop_triggered(void);                // did the e-stop fire?
void estop_clear(void);                    // reset the flag

#endif
