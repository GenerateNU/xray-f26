#include <zephyr/kernel.h>
#include <zephyr/drivers/uart.h>
#include <string.h>
#include <stdint.h>
#include "motion_commands.h"
#include "serial_conn.h"


//THESE ARE PLACEHOLDERS FOR TESTING!

#define SWEEP_STEPS 6000 //motor steps about 1.5 ft
#define ROW_SPACING  200 // motor steps about 0.6 in
#define ROWS 3


static const float steps_per_mm[3] = {
    (FULL_STEPS_PER_REV * MICROSTEPS) / (PI_F * XY_PINION_MM),                  // X = 12.73
    (FULL_STEPS_PER_REV * MICROSTEPS) / (PI_F * XY_PINION_MM),                  // Y = 12.73
    (FULL_STEPS_PER_REV * MICROSTEPS * Z_GEAR_RATIO) / (PI_F * Z_PINION_MM),    // Z = 300.8
};

// for conversion
int32_t mm_to_steps(int axis_index, float mm) {
    if (axis_index < 0 || axis_index >= 3) {
        return 0;
    }
    return (int32_t)(mm * steps_per_mm[axis_index]);
}

// for conversion
float steps_to_mm(int axis_index, int32_t steps) {
    if (axis_index < 0 || axis_index >= 3) {
        return 0.0f;
    }
    return steps / steps_per_mm[axis_index];
}




