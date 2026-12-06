#ifndef HOMING_H
#define HOMING_H

#include "stepgen.h"        // for enum axis_id

/*
    HOMING: drive each axis to its limit switch and call that spot 0.
        approach -> back off -> slow approach -> zero
    returns 0 if it worked, -1 on timeout (switch never fired) or if it got stopped.
*/
int home_axis(enum axis_id axis);
int home_all(void);         // Z -> X -> Y

#endif