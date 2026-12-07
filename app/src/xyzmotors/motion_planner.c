#include <zephyr/kernel.h>
#include <errno.h>

#include "motion_planner.h"
#include "motion_commands.h"
#include "motors.h"
#include "raster.h"
#include "motor_limit.h"


#define MAX_SCAN_MOVES 128


static volatile bool stop_requested = false;
static volatile bool scanning = false;

/* motors release this long after the last move ends.
   must be longer than any pause INSIDE a sequence (homing waits 600 ms between moves),
   so X/Y stay held for a whole homing / scan and only let go once it's really over */
#define IDLE_RELEASE_MS 1000
static int64_t last_motion_ms = 0;


int motion_planner_init(void) {
    return stepgen_init();
}

/* EVERY move goes through here: drivers on first, then step */
static int start_move(const struct move *move) {
    if (motors_wake() != 0) {
        return -EPERM;                      // power off, or a driver faulted waking up
    }
    last_motion_ms = k_uptime_get();
    return stepgen_start(move);
}

/* call often from main (every loop). releases the motors once nothing has moved for a while */
void motion_planner_idle_tick(void) {
    int64_t now = k_uptime_get();

    if (motion_planner_busy()) {
        last_motion_ms = now;               // still moving / mid-scan: keep the timer fresh
        return;
    }
    if (motors_powered() && now - last_motion_ms > IDLE_RELEASE_MS) {
        motors_rest();                      // does nothing if already released
    }
}


int motion_planner_jog(enum axis_id axis, int dir, uint32_t steps) {

    // 1. is it a real axis?
    if (axis < 0 || axis >= AXIS_COUNT) {
        return -EINVAL;
    }

    // 2. direction is 0 or 1, nothing else
    if (dir != 0 && dir != 1) {
        return -EINVAL;
    }

    // 3. no zero-step jogs, and no 23-day jogs either
    if (steps == 0 || steps > JOG_MAX_STEPS) {
        return -EINVAL;
    }

    // 4. drivers have to be on, and no e-stop (after STOP/ERROR: HOME first)
    if (!motors_powered() || estop_triggered()) {
        return -EPERM;
    }

    // 5. one move at a time (and no jogging mid-scan). the app has to wait (or send STOP)
    if (motion_planner_busy()) {                                  // FIX 3: was stepgen_busy()
        return -EBUSY;
    }

    // build the move card: only this axis gets steps, the other two stay 0
    struct move move = { 0 };
    move.steps[axis] = steps;
    move.dir[axis]   = dir;
    move.interval_us = JOG_INTERVAL_US;

    // wake the drivers + hand it to stepgen. this returns right away, the timer ISR does the stepping
    return start_move(&move);
}


/* anything that means "don't move": STOP/PAUSE/CANCEL, e-stop, or the drivers are off */
static bool must_not_move(void) {
    return stop_requested || estop_triggered() || !motors_powered() || !motors_hw_ok();
}

static int run_move_and_wait(const struct move *move) {

    if (must_not_move()) {
        return -1;                  // already told to stop / no power → don't start
    }

    if (start_move(move) != 0) {
        return -1;                  // couldn't start (or drivers wouldn't wake)
    }

    while (stepgen_busy()) {        // while the motor is still moving…
        handle_app_command();       // …keep listening, so STOP works mid-scan
        k_msleep(1);
    }

    // stopped by the app, e-stop, drivers off, or a limit fired mid-move? (the limit ISR only calls stepgen_stop())
    return (must_not_move() || limit_any_hit()) ? -1 : 0;
}


/* travel speed per axis (~12.5 mm/s, gentle for testing) */
static const uint32_t travel_us[3] = { 6284, 6284, 266 };   // X, Y, Z

/* drive to a target position, ONE axis at a time: Z first, then X, then Y */
static int travel_to(const int32_t target[3]) {
    const enum axis_id order[3] = { AXIS_Z, AXIS_X, AXIS_Y };

    for (int k = 0; k < 3; k++) {
        enum axis_id a = order[k];

        int32_t delta = target[a] - stepgen_get_position(a);          // how far, and which way?
        if (delta == 0) {
            continue;                                   // already there
        }

        struct move m = { 0 };
        m.dir[a]       = (delta > 0) ? 1 :0; // positive → forward (1)
        m.steps[a]     = (delta > 0) ? delta : -delta;  // the size, always positive
        m.interval_us  = travel_us[a];

        if (run_move_and_wait(&m) != 0) {
            return -1;                                  // stopped / limit → give up
        }
    }
    return 0;
}


int motion_planner_scan(const struct face *face) {
    if (face == NULL) {
        return -1;                  // not a real face number
    }

    static struct move plan[MAX_SCAN_MOVES];

    int n = raster_build(face, plan, MAX_SCAN_MOVES);
    if (n < 0) {
        return -1;                  // (not scanning yet, nothing to clear)
    }

    stop_requested = false;
    scanning = true;                // FIX 1: the scan starts

    if (travel_to(face->start_pos) != 0) {      // ← NEW: get to the corner first
        scanning = false;                        // leaving early: clear it!
        return -1;
    }


    for (int i = 0; i < n; i++) {
        if (run_move_and_wait(&plan[i]) != 0) {
            scanning = false;       // leaving early: clear it!
            return -1;
        }
    }

    scanning = false;               // done: clear it
    return 0;
}


bool motion_planner_busy(void) {    // FIX 2: only ONE of these now
    return stepgen_busy() || scanning;
}


void motion_planner_stop(void) {
    stop_requested = true;          // there has been a stop requested
    stepgen_stop();
}

/* for homing: run ONE move and wait. returns -1 if it got stopped (e.g. a limit fired).
   does NOT clear an old STOP: a STOP mid-homing has to end homing, not just one move */
int motion_planner_move_and_wait(const struct move *move) {
    return run_move_and_wait(move);
}

/* start of a fresh motion sequence (homing): forget any old STOP */
void motion_planner_clear_stop(void) {
    stop_requested = false;
}

bool motion_planner_stop_requested(void) {
    return stop_requested;
}