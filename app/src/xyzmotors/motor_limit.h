#ifndef MOTOR_LIMIT_H
#define MOTOR_LIMIT_H

#include <stdbool.h>
#include "stepgen.h"          // for enum axis_id

int  limits_init(void);                    // set up the 3 limit switch interrupts (call after axis_setup)
bool limit_is_hit(enum axis_id axis);      // did THIS axis's switch fire?
void limit_clear(enum axis_id axis);       // reset one axis's flag
bool limit_any_hit(void);                  // did ANY switch fire? (for the scan)

int  estop_init(void);                     // call AFTER motor_power() succeeds
bool estop_triggered(void);                // did the e-stop fire?
void estop_clear(void);                    // reset the flag

#endif