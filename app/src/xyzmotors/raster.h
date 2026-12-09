#ifndef RASTER_H
#define RASTER_H

#include <stdint.h>
#include "stepgen.h"              // brings enum axis_id + struct move along

/* mm -> driver steps at COMPILE time (for the face table). same numbers as steps_per_mm in raster.c:
   X/Y: 20 mm pinion = 12.73 steps/mm, Z: 25.4 mm pinion through 30:1 = 300.8 steps/mm (1/4 step) */
#define XY_STEPS_PER_MM  ((200.0f * MICROSTEPS) / (3.14159265f * 20.0f))
#define Z_STEPS_PER_MM   ((200.0f * MICROSTEPS * 30.0f) / (3.14159265f * 25.4f))
#define MM_XY(mm)        ((int32_t)((mm) * XY_STEPS_PER_MM))
#define MM_Z(mm)         ((int32_t)((mm) * Z_STEPS_PER_MM))

/* SCAN COORDINATES: every axis counts from its homed zero, POSITIVE = AWAY from its limit switch,
   whatever LIMIT_TOWARD_DIR says. directions in the face table: 1 = away from the switch, 0 = toward.
   (raster_build / travel_to turn them into the real DIR pin values) */
struct face {
    enum axis_id sweep_axis;      // which axis sweeps
    enum axis_id step_axis;       // which axis steps over between rows
    int32_t  sweep_steps;         // how far each sweep goes
    int32_t  row_spacing;         // how far each step over goes
    int32_t  rows;                // how many rows
    int      start_dir;           // direction of the FIRST sweep: 1 = away from the switch, 0 = toward
    int      step_dir;            // direction of every step over: 1 = away from the switch, 0 = toward
    uint32_t sweep_interval_us;   // sweep speed
    uint32_t step_interval_us;    // step-over speed
    int32_t  start_pos[3];        // first sweep's corner: steps from home, + = away from the switch (write it with MM_XY / MM_Z)
};

const struct face *face_get(int face_num);
int     raster_build(const struct face *f, struct move *out, int max_moves);
int32_t mm_to_steps(int axis_index, float mm);
float   steps_to_mm(int axis_index, int32_t steps);

#endif