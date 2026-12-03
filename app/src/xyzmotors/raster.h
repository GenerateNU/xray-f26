#ifndef RASTER_H
#define RASTER_H

#include <stdbool.h>    
#include <stdint.h>    
#include "motors.h"         

#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/counter.h>


// sweep vs step: 
    // sweep = the axis that is in charge when we are moving the sensor
    // step= when we are moving over to other axis/ or other general transportation of the motor.

struct face {
    enum axis_id sweep_axis;
    enum axis_id step_axis;
    int32_t sweep_steps;
    int32_t row_spacing;
    int32_t rows;
    int start_dir;
    int step_dir;
    const struct sweep_speed;
    const struct step_speed; 
    
};

int32_t mm_to_steps(int axis_index, float mm);
float steps_to_mm(int axis_index, int32_t steps);
void raster_sweep(struct face *face);

#endif