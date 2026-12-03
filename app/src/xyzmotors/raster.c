#include <zephyr/kernel.h>
#include <zephyr/drivers/uart.h>
#include <string.h>
#include <stdint.h>
#include "motion_commands.h"
#include "serial_conn.h"
#include "raster.h"


//THESE ARE PLACEHOLDERS FOR TESTING!

#define SWEEP_STEPS 6000 //motor steps about 1.5 ft
#define ROW_SPACING  200 // motor steps about 0.6 in
#define ROWS 3

#define FULL_STEPS_PER_REV  200          // 1.8° motor
#define MICROSTEPS          4            // 1/4 microstepping
#define PI_F                3.14159265f

#define XY_PINION_MM        20.0f
#define Z_PINION_MM         25.4f
#define Z_GEAR_RATIO        30.0f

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

void raster_sweep(struct face *face) {
    // sweep axis is the axis that is in charge when we are moving the sensor
    // step axis is when we are moving over to other axis/ or other general transportation of the motor.
    
    int32_t sweep_steps = face->sweep_steps;
    int32_t row_spacing = face->row_spacing;
    int32_t rows = face->rows;
    int start_dir = face->start_dir;
    int step_dir = face->step_dir;
    int sweep_speed = face->sweep_speed;
    int step_speed = face->step_speed;

    for (int i = 0; i < rows; i++) {
        // move along the sweep axis
        axis_move(face->sweep_axis, sweep_steps, start_dir, sweep_speed);
        // move along the step axis
        if (i < rows - 1) { // don't move after the last row
            axis_move(face->step_axis, row_spacing, step_dir, step_speed);
        }
        // reverse direction for next row
        start_dir = !start_dir;
    }
}




