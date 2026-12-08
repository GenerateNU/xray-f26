#ifndef RASTER_H
#define RASTER_H

#include <stdint.h>
#include "stepgen.h"              // brings enum axis_id + struct move along

struct face {
    enum axis_id sweep_axis;      // which axis sweeps
    enum axis_id step_axis;       // which axis steps over between rows
    int32_t  sweep_steps;         // how far each sweep goes
    int32_t  row_spacing;         // how far each step over goes
    int32_t  rows;                // how many rows
    int      start_dir;           // direction of the FIRST sweep (0/1)
    int      step_dir;            // direction of every step over (0/1)
    uint32_t sweep_interval_us;   // sweep speed
    uint32_t step_interval_us;    // step-over speed
    int32_t  start_pos[3];        // where this face's first sweep starts (X, Y, Z steps from home)
};

const struct face *face_get(int face_num);
int     raster_build(const struct face *f, struct move *out, int max_moves);
int32_t mm_to_steps(int axis_index, float mm);
float   steps_to_mm(int axis_index, int32_t steps);

#endif