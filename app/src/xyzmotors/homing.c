
#include <zephyr/kernel.h>          // k_msleep, printk
#include <errno.h>                  // EINTR
#include "motors.h"                 // x_axis, y_axis, z_axis
#include "stepgen.h"                // stepgen_set_position
#include "motion_planner.h"         // motion_planner_move_and_wait, mark/clear homed
#include "motor_limit.h"            // limit_clear, limit_is_hit, limit_is_pressed, limit_toward_dir
#include "raster.h"                 // mm_to_steps
#include "homing.h"                 // its own header
#include "run_mode.h"               // HOME_Z (PRE-ASSEMBLE skips Z)

#define HOME_SETTLE_MS 600      // wait for the switch's ~0.5 s filter to "let go"

static const char axis_letter[AXIS_COUNT] = { 'X', 'Y', 'Z' };

struct home_cfg {
    uint32_t approach_us;       // 1st approach speed
    uint32_t slow_us;           // 2nd approach speed (slower = more precise)
    uint32_t backoff_steps;     // how far to back off / pull off the switch (~10 mm)
    uint32_t fallback_max_steps;// give-up distance while the axis length is unknown (AXIS_TRAVEL_MM = 0)
};
/* direction toward the switch: LIMIT_TOWARD_DIR_* in motor_limit.h */

static const struct home_cfg home_cfg[AXIS_COUNT] = {
    [AXIS_X] = { .approach_us = STEP_US(19600), .slow_us = STEP_US(39200),
                 .backoff_steps = STEPS(127),  .fallback_max_steps = STEPS(32000)  },   // ~4 mm/s, then ~2 mm/s
    [AXIS_Y] = { .approach_us = STEP_US(19600), .slow_us = STEP_US(39200),
                 .backoff_steps = STEPS(127),  .fallback_max_steps = STEPS(32000)  },
    [AXIS_Z] = { .approach_us = STEP_US(830),   .slow_us = STEP_US(1660),
                 .backoff_steps = STEPS(3008), .fallback_max_steps = STEPS(450000) },
};

/* how far the first approach may go before we call it a timeout:
   axis travel + the pull-off + 10% margin once the length is known, else the old fallback
   (which is far too long: ~2.5 m X/Y, ~1.5 m Z) */
static uint32_t approach_max_steps(enum axis_id axis) {
    int32_t travel = limit_soft_max(axis);
    if (travel <= 0) {
        return home_cfg[axis].fallback_max_steps;
    }
    return (uint32_t)((travel + (int32_t)home_cfg[axis].backoff_steps) * 11 / 10);
}

/* STOP from the app, e-stop, or drivers off = give up on homing right now */
static bool homing_aborted(void) {
    return motion_planner_stop_requested() || estop_triggered() || !motors_powered();
}

/* move one axis, and then wait.
   a limit switch ending the move is NORMAL here (that's how homing finds 0), so that's not an error.
   returns -1 if homing got aborted, or if the move couldn't even start. */
static int home_move(enum axis_id axis, int dir, uint32_t steps, uint32_t interval_us) {
    struct move m = { 0 };
    m.steps[axis]  = steps;
    m.dir[axis]    = dir;
    m.interval_us  = interval_us;

    int r = motion_planner_move_and_wait(&m);
    if (homing_aborted()) {
        printk("ERROR! %c homing aborted (STOP / e-stop / power)\n", axis_letter[axis]);
        return -1;
    }
    if (r != 0 && r != -EINTR) {
        // never started: bad interval (e.g. too slow for the timer), refused, driver fault...
        printk("ERROR! %c homing move could not start (%d)\n", axis_letter[axis], r);
        return -1;
    }
    return 0;                   // ran to the end, or a limit switch ended it (normal)
}

/* back off the switch and wait until it reads released (its filter is slow) */
static int pull_off(enum axis_id axis, const char *when) {
    const struct home_cfg *c = &home_cfg[axis];
    int away = !limit_toward_dir(axis);

    if (home_move(axis, away, c->backoff_steps, c->slow_us) != 0) return -1;
    k_msleep(HOME_SETTLE_MS);

    if (limit_is_pressed(axis)) {
        printk("ERROR! %c switch still pressed after backing off (%s)\n", axis_letter[axis], when);
        return -1;              // back-off too short, or the switch is stuck / miswired
    }
    return 0;
}

/*
    approach (fast) -> back off -> slow approach -> PULL OFF -> zero
    the zero is ~10 mm OFF the switch, so the switch is released afterwards:
    a move back toward it fires the switch ISR again (a pressed switch wouldn't)
*/
int home_axis(enum axis_id axis) {
    const struct home_cfg *c = &home_cfg[axis];
    int toward = limit_toward_dir(axis);

    // already on the switch? back off first
    if (limit_is_pressed(axis)) {
        if (pull_off(axis, "start") != 0) return -1;
    }

    // APPROACH
    limit_clear(axis);
    if (home_move(axis, toward, approach_max_steps(axis), c->approach_us) != 0) return -1;
    if (!limit_is_hit(axis)) {
        printk("ERROR! %c homing timeout (approach): switch never fired\n", axis_letter[axis]);
        return -1;
    }

    // BACK OFF + let the filter release
    if (pull_off(axis, "after approach") != 0) return -1;

    // SLOW APPROACH (should hit within ~2x the back-off)
    limit_clear(axis);
    if (home_move(axis, toward, c->backoff_steps * 2, c->slow_us) != 0) return -1;
    if (!limit_is_hit(axis)) {
        printk("ERROR! %c homing timeout (slow)\n", axis_letter[axis]);
        return -1;
    }

    // PULL OFF, then ZERO here (switch released)
    if (pull_off(axis, "pull-off") != 0) return -1;
    stepgen_set_position(axis, 0);
    limit_clear(axis);                               // so the first scan doesn't think a limit fired!
    printk("%c homed (zero = %u steps off the switch)\n", axis_letter[axis], c->backoff_steps);
    return 0;
}

/* Z first (lifts the sensor out of the way), then X, then Y.
   PRE-ASSEMBLE (HOME_Z = 0): X then Y only. Z isn't touched: its height is set by jogging, and
   main.c takes wherever Z is at SCAN start as the scan height. no soft limits on Z, but its
   switch + back-off still work */
int home_all(void) {
    motion_planner_clear_homed();       // old zero is void: soft limits off while homing
    motion_planner_clear_stop();        // fresh start: an OLD stop shouldn't block homing (a new one will)
    limit_clear(AXIS_X);                // homing handles the switches itself: drop stale flags,
    limit_clear(AXIS_Y);                // otherwise limit_any_hit() makes every move look "stopped"
    limit_clear(AXIS_Z);

    uint8_t homed = 0;
#if HOME_Z
    if (home_axis(AXIS_Z) != 0) return -1;
    homed |= BIT(AXIS_Z);
#else
    printk("PRE-ASSEMBLE: Z not homed (jog only)\n");
#endif
    if (home_axis(AXIS_X) != 0) return -1;
    homed |= BIT(AXIS_X);
    if (home_axis(AXIS_Y) != 0) return -1;
    homed |= BIT(AXIS_Y);

    motion_planner_mark_homed(homed);   // zero is real now for these axes: soft limits on (if their length is known)
    return 0;
}
