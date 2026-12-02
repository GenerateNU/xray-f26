#ifndef STEPGEN_H
#define STEPGEN_H

#include <stdbool.h>    
#include <stdint.h>    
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

#define STEPGEN_MIN_INTERVAL_US 100     // 10 kHz step rate max
#define STEPGEN_MAX_INTERVAL_US 65535   // TIM6 is a 16-bit timer @ 1 tick = 1 us

int stepgen_init(void);
int stepgen_start(const struct move *move);
bool stepgen_busy(void);
void stepgen_stop(void);
int32_t step_gen_get_pos(int axis_position);
void step_gen_set_pos(int axis_position, int32_t new_pos);


#endif
