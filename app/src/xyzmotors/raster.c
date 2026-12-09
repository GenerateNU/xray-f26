#include <zephyr/kernel.h>
#include <string.h>
#include <stdint.h>
#include "raster.h"
#include "motor_limit.h"        // limit_toward_dir: face dirs are "away/toward the switch"


#define FULL_STEPS_PER_REV  200          // 1.8° motor
// MICROSTEPS comes from stepgen.h (FULL_STEP switch), via raster.h
#define PI_F                3.14159265f

#define XY_PINION_MM        20.0f
#define Z_PINION_MM         25.4f
#define Z_GEAR_RATIO        30.0f


static const float steps_per_mm[3] = {
    (FULL_STEPS_PER_REV * MICROSTEPS) / (PI_F * XY_PINION_MM),                  // X = 12.73
    (FULL_STEPS_PER_REV * MICROSTEPS) / (PI_F * XY_PINION_MM),                  // Y = 12.73
    (FULL_STEPS_PER_REV * MICROSTEPS * Z_GEAR_RATIO) / (PI_F * Z_PINION_MM),    // Z = 300.8
};


/* MACHINE TRAVEL (motor_limit.c): X 1150, Y 1900, Z 850 mm total. the homed zero sits 10 mm off the
   switch and the far end keeps a 10 mm margin, so a corner may be at most X 1130 / Y 1880 / Z 830 mm.
   start_pos is in mm from home (+ = away from the switch). sweeps / rows are still in steps.
   PLACEHOLDERS: real sizes/spacing TBD (ask Michael + Deven).
   Which face is which number: confirm with the app.
   MUST be above face_get, since C reads top to bottom. */
static const struct face face_table[5] = {
    {   // face 1: top (sweep X, step over Y)
        .sweep_axis = AXIS_X, .step_axis = AXIS_Y,
        .sweep_steps = STEPS(6000),  .row_spacing = STEPS(200),  .rows = 3,
        .start_dir = 1,       .step_dir = 1,    // sweep X away from home (471 mm), step Y away from home
        .sweep_interval_us = STEP_US(1000), .step_interval_us = STEP_US(500),     // Y step-over at jog speed (~157 mm/s)
        .start_pos = { MM_XY(0), MM_XY(0), MM_Z(200) },       // mm. TODO: real corner (needs the face sizes + standoff)
    },
    {   // face 2: front (sweep X, step over Z)
        .sweep_axis = AXIS_X, .step_axis = AXIS_Z,
        .sweep_steps = STEPS(6000),  .row_spacing = STEPS(4700), .rows = 3,   // 4700 Z steps ≈ 15.6 mm
        .start_dir = 1,       .step_dir = 1,    // sweep X away from home, step Z away from its switch
        .sweep_interval_us = STEP_US(1000), .step_interval_us = STEP_US(1000),    // Z slow for testing
        .start_pos = { MM_XY(0), MM_XY(0), MM_Z(200) },       // mm. TODO: real corner
    },
    {   // face 3: right (sweep Y, step over Z)
        .sweep_axis = AXIS_Y, .step_axis = AXIS_Z,
        .sweep_steps = STEPS(6000),  .row_spacing = STEPS(4700), .rows = 3,
        .start_dir = 1,       .step_dir = 1,
        .sweep_interval_us = STEP_US(500), .step_interval_us = STEP_US(1000),
        .start_pos = { MM_XY(1130), MM_XY(0), MM_Z(200) },    // mm: X far end. TODO: real corner
    },
    {   // face 4: back (sweep X, step over Z)
        .sweep_axis = AXIS_X, .step_axis = AXIS_Z,
        .sweep_steps = STEPS(6000),  .row_spacing = STEPS(4700), .rows = 3,
        .start_dir = 0,       .step_dir = 1,    // starts at the X far end: sweep X back TOWARD home (away would leave the travel)
        .sweep_interval_us = STEP_US(1000), .step_interval_us = STEP_US(1000),
        .start_pos = { MM_XY(1130), MM_XY(1880), MM_Z(200) },  // mm: X + Y far end. TODO: real corner
    },
    {   // face 5: left (sweep Y, step over Z)
        .sweep_axis = AXIS_Y, .step_axis = AXIS_Z,
        .sweep_steps = STEPS(6000),  .row_spacing = STEPS(4700), .rows = 3,
        .start_dir = 1,       .step_dir = 1,
        .sweep_interval_us = STEP_US(500), .step_interval_us = STEP_US(1000),
        .start_pos = { MM_XY(0), MM_XY(0), MM_Z(200) },       // mm: X home side (was -1200: behind home, impossible). TODO: real corner
    },
};


const struct face *face_get(int face_num) {
    if (face_num < 1 || face_num > 5) {
        return NULL;                       // not a real face
    }
    return &face_table[face_num - 1];      // faces are 1-5, boxes are 0-4
}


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


int raster_build(const struct face *f, struct move *out, int max_moves) {

    int count = 0;                    // cards filled so far
    int dir   = f->start_dir;         // our own copy (this one FLIPS)

    for (int32_t i = 0; i < f->rows; i++) {

        // da sweep
        if (count >= max_moves) return -1;
        memset(&out[count], 0, sizeof(struct move));
        out[count].steps[f->sweep_axis] = f->sweep_steps;
        out[count].dir[f->sweep_axis]   = dir ? !limit_toward_dir(f->sweep_axis)      // 1 = away from the switch
                                              :  limit_toward_dir(f->sweep_axis);     // 0 = toward it
        out[count].interval_us          = f->sweep_interval_us;
        count++;

        // the step over (not after the last row)
        if (i < f->rows - 1) {
            if (count >= max_moves) return -1;
            memset(&out[count], 0, sizeof(struct move));
            out[count].steps[f->step_axis] = f->row_spacing;
            out[count].dir[f->step_axis]   = f->step_dir ? !limit_toward_dir(f->step_axis)   // 1 = away
                                                         :  limit_toward_dir(f->step_axis);  // 0 = toward
            out[count].interval_us         = f->step_interval_us;
            count++;
        }

        dir = !dir;                   // flip for the next row
    }

    return count;                     // how many cards we filled
}