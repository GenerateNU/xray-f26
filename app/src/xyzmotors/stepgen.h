#ifndef STEPGEN_H
#define STEPGEN_H

#include <stdbool.h>      // bool
#include <stdint.h>       // uint32_t, int32_t

/* ======================= STEP MODE =======================
   FULL_STEP 1 = drivers in full-step mode (no microstepping): 200 steps / motor rev
   FULL_STEP 0 = 1/4 microstepping: 800 steps / motor rev
   every step count + step interval in the code was tuned for 1/4 microstepping.
   wrap them in STEPS() / STEP_US() so the real distance + speed stay the same in both modes. */
#define FULL_STEP        0
#define MICROSTEPS       (FULL_STEP ? 1 : 4)

#define TUNED_MICROSTEPS 4                                  // what the numbers below were written for
#define STEP_SCALE       (TUNED_MICROSTEPS / MICROSTEPS)    // 4 in full step, 1 in 1/4
#define STEPS(n)         ((n) / STEP_SCALE)                 // 1/4-step count  --> real driver steps
#define STEP_US(us)      ((us) * STEP_SCALE)                // 1/4-step interval --> real interval (same speed)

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