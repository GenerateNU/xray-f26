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

/* ON ONLY WHEN NEEDED, PER AXIS:
   - a move turns on ONLY the axes it steps (motors_wake(mask))
   - each axis has its own timer: IDLE_RELEASE_MS after ITS last step it's turned off,
     even mid-scan (e.g. X goes off during a long Z step-over, back on for the next sweep)
   - Z is released too (relies on the 30:1 gearbox holding it up: see release_when_idle)
   must be longer than short pauses inside a sequence (homing waits 600 ms between moves,
   face 1's Y step-over is ~0.6 s) so an axis isn't toggled off/on for nothing */
#define IDLE_RELEASE_MS 1000
static int64_t last_motion_ms[AXIS_COUNT] = { 0, 0, 0 };
static uint8_t moving_mask = 0;             // which axes the current/last move steps


int motion_planner_init(void) {
    return stepgen_init();
}

/* which axes does this move actually step? BIT(0)=X, BIT(1)=Y, BIT(2)=Z */
static uint8_t move_axes(const struct move *move) {
    uint8_t mask = 0;
    for (int a = 0; a < AXIS_COUNT; a++) {
        if (move->steps[a] > 0) {
            mask |= BIT(a);
        }
    }
    return mask;
}

/* ======================= SAFETY CHECK BEFORE EVERY MOVE ======================= */

/* the power_id from the last good home_all(). 0 = not homed. soft limits only count while
   this still matches motors_power_id(): a power cycle (STOP, error, idle power-down) means
   the carriages may have been pushed, so the zero can't be trusted anymore */
static uint32_t homed_power_id = 0;
static uint8_t  homed_mask     = 0;     // which axes were homed (BIT(0)=X ...). PRE-ASSEMBLE: X+Y only

void motion_planner_mark_homed(uint8_t axis_mask) {
    homed_power_id = motors_power_id();
    homed_mask     = axis_mask;
}
void motion_planner_clear_homed(void) { homed_power_id = 0; homed_mask = 0; }

bool motion_planner_soft_limits_active(void) {
    return homed_power_id != 0 && homed_power_id == motors_power_id() && motors_powered();
}

static const char axis_letter[AXIS_COUNT] = { 'X', 'Y', 'Z' };

/* 0 = this move is allowed.
   -EACCES: it moves an axis TOWARD a switch that's already pressed. the switch ISR only
            fires on the edge to "pressed", so nothing else would stop it (hard stop!)
   -EDOM:   the board is homed and the move would end outside the axis travel */
static int check_move(const struct move *move) {
    bool soft = motion_planner_soft_limits_active();

    for (int a = 0; a < AXIS_COUNT; a++) {
        if (move->steps[a] == 0) {
            continue;
        }
        bool toward_switch = (move->dir[a] == limit_toward_dir(a));

        if (toward_switch && limit_is_pressed(a)) {
            printk("REFUSED: %c switch is pressed, won't move toward it (move away first)\n",
                   axis_letter[a]);
            return -EACCES;
        }

        if (soft && (homed_mask & BIT(a))) {      // only axes that were really homed (not Z in PRE-ASSEMBLE)
            // distance from the homed zero, counted AWAY from the switch: 0 .. soft max
            int64_t from_home = (limit_toward_dir(a) == 0) ? stepgen_get_position(a)
                                                           : -stepgen_get_position(a);
            from_home += toward_switch ? -(int64_t)move->steps[a] : (int64_t)move->steps[a];

            int32_t max = limit_soft_max(a);
            if (from_home < 0 || (max > 0 && from_home > max)) {
                printk("REFUSED: %c would end at %d steps from home (allowed 0..%d)\n",
                       axis_letter[a], (int)from_home, max);   // max 0 = no soft max (length unknown)
                return -EDOM;
            }
        }
    }
    return 0;
}

/* EVERY move goes through here: safety check, then only the axes it uses get turned on, then step */
static int start_move(const struct move *move) {
    int ok = check_move(move);
    if (ok != 0) {
        return ok;                          // into a pressed switch / outside the soft limits
    }

    uint8_t mask = move_axes(move);

    if (motors_wake(mask) != 0) {
        return -EPERM;                      // power off, or a driver faulted waking up
    }

    int64_t now = k_uptime_get();
    for (int a = 0; a < AXIS_COUNT; a++) {
        if (mask & BIT(a)) {
            last_motion_ms[a] = now;
        }
    }
    moving_mask = mask;
    return stepgen_start(move);
}

/* call often (main loop, and while waiting on a scan move).
   turns each axis off once IT hasn't moved for IDLE_RELEASE_MS */
void motion_planner_idle_tick(void) {
    if (!motors_powered()) {
        return;                             // everything is already off
    }

    int64_t now = k_uptime_get();
    bool busy = stepgen_busy();

    for (int a = 0; a < AXIS_COUNT; a++) {
        if (busy && (moving_mask & BIT(a))) {
            last_motion_ms[a] = now;        // stepping right now: keep its timer fresh
        } else if (now - last_motion_ms[a] > IDLE_RELEASE_MS) {
            motors_rest_axis(a);            // does nothing if already off
        }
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

/* 0       = the move ran to the end
   -EINTR  = it started but got stopped (STOP/PAUSE/CANCEL, e-stop, power, or a limit switch)
   other   = it never started (start_move's reason: -EACCES / -EDOM / -EPERM / ...) */
static int run_move_and_wait(const struct move *move) {

    if (must_not_move()) {
        return -EINTR;              // already told to stop / no power → don't start
    }

    int r = start_move(move);
    if (r != 0) {
        return r;                   // couldn't start (refused, bad interval, drivers wouldn't wake)
    }

    while (stepgen_busy()) {        // while the motor is still moving…
        handle_app_command();       // …keep listening, so STOP works mid-scan
        motion_planner_idle_tick(); // …and turn off axes that aren't in this move anymore
        k_msleep(1);
    }

    // stopped by the app, e-stop, drivers off, or a limit fired mid-move? (the limit ISR only calls stepgen_stop())
    return (must_not_move() || limit_any_hit()) ? -EINTR : 0;
}


/* travel speed per axis (~12.5 mm/s, gentle for testing) */
static const uint32_t travel_us[3] = { STEP_US(6284), STEP_US(6284), STEP_US(266) };   // X, Y, Z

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

        int r = run_move_and_wait(&m);
        if (r != 0) {
            return r;                                   // stopped / limit / refused → give up
        }
    }
    return 0;
}


/* 0 = face done. -EINTR = stopped / limit / e-stop. -EACCES / -EDOM = a move was refused
   (into a pressed switch / outside the soft limits). -EINVAL / -ENOMEM = bad face / plan too big */
int motion_planner_scan(const struct face *face) {
    if (face == NULL) {
        return -EINVAL;             // not a real face number
    }

    static struct move plan[MAX_SCAN_MOVES];

    int n = raster_build(face, plan, MAX_SCAN_MOVES);
    if (n < 0) {
        return -ENOMEM;             // (not scanning yet, nothing to clear)
    }

    stop_requested = false;
    scanning = true;                // FIX 1: the scan starts

    int r = travel_to(face->start_pos);         // get to the corner first
    if (r != 0) {
        scanning = false;                        // leaving early: clear it!
        return r;
    }

    for (int i = 0; i < n; i++) {
        r = run_move_and_wait(&plan[i]);
        if (r != 0) {
            scanning = false;       // leaving early: clear it!
            return r;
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

/* for homing: run ONE move and wait. -EINTR if it got stopped (e.g. a limit fired: normal
   while homing), another negative code if it couldn't start (see run_move_and_wait).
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


/* ======================= LIMIT SWITCH BACK-OFF ======================= */

#define LIMIT_SETTLE_MS 600     // the switch's ~0.5 s filter: wait this long before trusting "released"

/* back-off speed per axis: X/Y ~25 mm/s, Z ~3.3 mm/s (both run flat, no ramp) */
static const uint32_t backoff_us[AXIS_COUNT] = { STEP_US(3142), STEP_US(3142), STEP_US(1000) };

/* one move of `mm` AWAY from axis a's switch. 0 = ran to the end */
static int backoff_move(enum axis_id a, float mm) {
    struct move m = { 0 };
    m.steps[a]    = (uint32_t)mm_to_steps(a, mm);
    m.dir[a]      = !limit_toward_dir(a);
    m.interval_us = backoff_us[a];
    return run_move_and_wait(&m);       // STOP / e-stop / another switch -> not 0
}

int motion_planner_limit_backoff(int *axis_out) {
    bool hit[AXIS_COUNT];
    int  first = -1;

    for (int a = 0; a < AXIS_COUNT; a++) {
        hit[a] = limit_is_hit(a);
        if (hit[a] && first < 0) {
            first = a;
        }
    }
    if (axis_out) {
        *axis_out = first;
    }
    if (first < 0) {
        return 0;                       // no switch fired: nothing to do
    }

    motion_planner_clear_stop();        // an old PAUSE must not block the back-off (a NEW STOP still does)
    int result = 0;

    for (int a = 0; a < AXIS_COUNT; a++) {
        if (!hit[a]) {
            continue;
        }
        limit_clear(a);                 // otherwise every back-off move looks "stopped by a limit"

        // 1. away in chunks until the switch lets go
        float moved = 0.0f;
        while (limit_is_pressed(a) && moved < LIMIT_BACKOFF_MAX_MM) {
            if (backoff_move(a, LIMIT_BACKOFF_CHUNK_MM) != 0) {
                printk("ERROR! %c limit back-off interrupted\n", axis_letter[a]);
                return -1;
            }
            moved += LIMIT_BACKOFF_CHUNK_MM;
            k_msleep(LIMIT_SETTLE_MS);
        }
        if (limit_is_pressed(a)) {
            printk("ERROR! %c switch still pressed after backing off %d mm (stuck / miswired?)\n",
                   axis_letter[a], (int)moved);
            result = -1;
            continue;
        }

        // 2. then well clear of it
        if (backoff_move(a, LIMIT_CLEAR_MM) != 0) {
            printk("ERROR! %c limit back-off interrupted\n", axis_letter[a]);
            return -1;
        }
        limit_clear(a);
        printk("%c backed off its switch (%d mm)\n", axis_letter[a], (int)(moved + LIMIT_CLEAR_MM));
    }
    return result;
}
