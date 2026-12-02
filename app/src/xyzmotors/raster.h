#ifndef RASTER_H
#define RASTER_H

#include <stdbool.h>    
#include <stdint.h>    
#include "motors.h"         

#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/counter.h>


static const float steps_per_mm[3];
int32_t mm_to_steps(int axis_index, float mm);
float steps_to_mm(int axis_index, int32_t steps);

#endif