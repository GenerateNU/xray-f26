#ifndef STEPGEN_H
#define STEPGEN_H

#include <stdbool.h>        
#include "motors.h"         

#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/counter.h>

/* 
    This is for the ISR, Brehensen(?), and the timer for the motion planner
*/

struct move{
    uint32_t steps[3];          // total steps to move
    int dir[3];
    uint32_t interval_us;     // time between steps
};

int stepgen_init(void);
int stepgen_start(const struct move *move);
bool stepgen_busy(void);
void stepgen_stop(void);



#endif
