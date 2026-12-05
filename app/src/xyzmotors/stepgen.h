#ifndef STEPGEN_H
#define STEPGEN_H

#include <stdbool.h>      // bool
#include <stdint.h>       // uint32_t, int32_t

/* index order MUST match the axes[] array in stepgen.c */
enum axis_id {
    AXIS_X = 0,
    AXIS_Y = 1,
    AXIS_Z = 2,
    AXIS_COUNT
};

struct move {
    uint32_t steps[3];
    int      dir[3];
    uint32_t interval_us;
};

int     stepgen_init(void);
int     stepgen_start(const struct move *move);
bool    stepgen_busy(void);
void    stepgen_stop(void);
int32_t stepgen_get_position(int axis_index);
void    stepgen_set_position(int axis_index, int32_t value);

#endif