#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <math.h>
#include "rot_motors.h"

/*
    MOTOR BOARD STATE MACHINE (pan + tilt), based on the Main Board's FSM

    The IMU and distance sensor run in their own threads and keep printing on their own. This file only runs the motors will add the sensors once the interrupt pins are soldered to it .

    CASE HOMING
        turn the motors on and find position 0 for tilt, then pan.
        limit switches connected   -> creep toward each switch, back off a little = 0
        limit switches NOT connected -> wherever the motors are now = 0
        <EXIT WHEN> homing success -> CASE IDLE 
                    homing fails   -> CASE ERROR 

    CASE IDLE
        wait for a command. LATER : commands will come from the Main Board (CAN / UART).
        FOR NOW : a test thread sends them (via TEST_MODE) through the same queue.
        <EXITs WHEN> command given -> CASE TASK

    CASE TASK
        [COMMAND]        GO_TO_FACE + face / HOME / STOP
        [MOTION PLAN]    face -> target pan + tilt angles -> how far each motor moves
        [MOTION EXECUTE] tilt it first, then pan it and then , with the speed ramp
        <EXIT WHEN> move done                    -> CASE TASK COMPLETED
                    limit switch hit / nFAULT     -> CASE ERROR (critical)

    CASE TASK COMPLETED
        report "done" , then wait up to 2 minutes for another command.
        <EXIT WHEN> new command          -> CASE TASK
                    no command in 2 min  -> CASE STOP MACHINE

    CASE ERROR ( critical: nFAULT / limit switch / homing failed )
        motors are turned off , LED blinks fast.
        <EXIT WHEN> a HOME command (the "full reset") -> CASE HOMING
                    (pressing RESET on the board also restarts at CASE HOMING)

    CASE STOP MACHINE
        move pan + tilt back to 0 default settings , then turn the motors off.
        <EXIT WHEN> parked -> CASE IDLE (the next command homes first)

    Non-critical errors (radiation) are handled by the Main Board, not here.
*/

/* settings  */

#define PAN_AXIS            (&r2_axis)
#define TILT_AXIS           (&r1_axis)

/* 1 = a test thread sends face commands by itself. 0 = wait for real commands. */
#define TEST_MODE           1
#define TEST_PAUSE_MS       5000      // test thread waits this long at each face

/* limit switches: 0 = NOT connected (ignored), 1 = connected (used for homing + safety) */
#define USE_LIMIT_SWITCHES  0

/* MUST match MICROSTEPS in rot_motors.c (1 = full stepping for  4 = 1/4 microstepping) */
#define MICROSTEPS          1
#define STEPS_PER_DEG       (200.0 * MICROSTEPS / 360.0)

/* set to 1 if a motor turns the wrong way for positive angles */
#define PAN_INVERT          0
#define TILT_INVERT         0

/* homing (only used when USE_LIMIT_SWITCHES = 1) */
#define PAN_HOME_DIR        -1        // which way to creep to find the switch: -1 or +1
#define TILT_HOME_DIR       -1
#define HOME_MAX_DEG        360.0     // give up if no switch within this far
#define HOME_BACKOFF_DEG    5.0       // after the switch, back off this far = position 0

/* speed (scaled automatically if MICROSTEPS changes) */
#define CRUISE_INTERVAL_US  (20000 / MICROSTEPS)   // 15 RPM
#define START_INTERVAL_US   (40000 / MICROSTEPS)   // half speed at the start and end of a move
#define HOME_INTERVAL_US    (40000 / MICROSTEPS)   // slow and steady while homing
#define RAMP_STEPS          (15 * MICROSTEPS)
#define STEP_PULSE_US       10
#define SETTLE_MS           300

#define TASK_DONE_TIMEOUT_MS (2 * 60 * 1000)       // 2 minutes with no command -> stop machine

/*  faces  */

/* where pan and tilt need to be for each face, in degrees from position 0 */
struct face {
    const char *name;
    double pan_deg;
    double tilt_deg;
};

static const struct face faces[] = {
    { "TOP",     0.0,  90.0 },
    { "FRONT",   0.0, -90.0 },
    { "RIGHT",  90.0, -90.0 },
    { "BACK",  180.0, -90.0 },
    { "LEFT",  270.0, -90.0 },
};
#define NUM_FACES ((int)(sizeof(faces) / sizeof(faces[0])))

/* ================= commands ================= */

/*
    what the Main Board will ask for. Anything that wants the motors to do
    something puts a command in cmd_q: for now the test thread, later the
    CAN / UART code from the Main Board.
*/
enum cmd_type {
    CMD_GO_TO_FACE,
    CMD_HOME,
    CMD_STOP,
};

struct motor_cmd {
    enum cmd_type type;
    int face;                 // which face, for CMD_GO_TO_FACE (index into faces[])
};

K_MSGQ_DEFINE(cmd_q, sizeof(struct motor_cmd), 8, 4);   // up to 8 waiting commands
K_SEM_DEFINE(task_done_sem, 0, 1);                       // given every time a task finishes

/* ================= states ================= */

enum state {
    STATE_HOMING,
    STATE_IDLE,
    STATE_TASK,
    STATE_TASK_COMPLETED,
    STATE_ERROR_CRITICAL,
    STATE_STOP_MACHINE,
};

static const char *state_names[] = {
    "HOMING", "IDLE", "TASK", "TASK COMPLETED", "ERROR (critical)", "STOP MACHINE",
};

/* how a move ended */
enum move_result {
    MOVE_OK,
    MOVE_LIMIT,               // a limit switch was hit
    MOVE_FAULT,               // a driver reported nFAULT
};

static struct motor_cmd current_cmd;
static bool cmd_waiting = false;      // a command arrived while the motors were off
static bool motors_on = false;
static double pan_pos_deg = 0.0;      // where pan and tilt are right now
static double tilt_pos_deg = 0.0;

#define USER_NODE DT_PATH(zephyr_user)
static const struct gpio_dt_spec armed_motor = GPIO_DT_SPEC_GET(USER_NODE, armed_motor_gpios);
static const struct gpio_dt_spec fw_status_led = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);

/* ================= helpers ================= */

/* LATER: this sends the message to the Main Board. For now it just prints. */
static void report(const char *msg)
{
    printk("[MOTOR BOARD] %s\n", msg);
}

static void setup_failed(void)
{
    while (true) {                      // slow blink forever = setup failed
        gpio_pin_toggle_dt(&fw_status_led);
        k_msleep(500);
    }
}

/* nFAULT is active low, so 1 = FAULT */
static bool driver_fault(void)
{
    return gpio_pin_get_dt(&PAN_AXIS->nfault) == 1 || gpio_pin_get_dt(&TILT_AXIS->nfault) == 1;
}

/* how long to wait for step i of total: slow at both ends, cruise in the middle */
static uint32_t step_interval_us(int i, int total)
{
    int from_edge = MIN(i, total - 1 - i);

    if (from_edge >= RAMP_STEPS) {
        return CRUISE_INTERVAL_US;
    }
    return START_INTERVAL_US - (START_INTERVAL_US - CRUISE_INTERVAL_US) * from_edge / RAMP_STEPS;
}

/* one STEP pulse, then wait the rest of the step time */
static void one_step(const struct rot_axis *axis, uint32_t interval_us)
{
    gpio_pin_set_dt(&axis->step, 1);
    k_busy_wait(STEP_PULSE_US);
    gpio_pin_set_dt(&axis->step, 0);
    k_busy_wait(interval_us - STEP_PULSE_US);
}

/* set DIR for "+" or "-", taking the invert setting into account */
static void set_dir(const struct rot_axis *axis, bool positive, int invert)
{
    int dir = positive ? 1 : 0;

    if (invert) {
        dir = !dir;
    }
    gpio_pin_set_dt(&axis->dir, dir);
    k_busy_wait(1000);                  // DIR settles before the first step
}

/*
    [MOTION EXECUTE] move one motor by this many degrees (+ one way, - the other).
    *moved_deg = how far it really went (less if it had to stop).
*/
static enum move_result move_axis(const struct rot_axis *axis, double degrees, int invert,
                                  double *moved_deg)
{
    int steps = (int)(fabs(degrees) * STEPS_PER_DEG + 0.5);
    int moved = 0;
    enum move_result result = MOVE_OK;

    *moved_deg = 0.0;
    if (steps == 0) {
        return MOVE_OK;                 // already there
    }

    set_dir(axis, degrees >= 0, invert);
    gpio_pin_set_dt(&fw_status_led, 1); // LED on while moving

    for (int i = 0; i < steps; i++) {
        if (driver_fault()) {
            result = MOVE_FAULT;
            break;
        }
        if (USE_LIMIT_SWITCHES && gpio_pin_get_dt(&axis->limit) == 1) {
            result = MOVE_LIMIT;
            break;
        }
        one_step(axis, step_interval_us(i, steps));
        moved++;
    }

    gpio_pin_set_dt(&fw_status_led, 0);
    k_msleep(SETTLE_MS);

    *moved_deg = (degrees >= 0) ? moved / STEPS_PER_DEG : -(moved / STEPS_PER_DEG);
    return result;
}

/* [MOTION PLAN + EXECUTE] go to a face: tilt first, then pan */
static enum move_result go_to_face(int face)
{
    const struct face *f = &faces[face];
    double moved;
    enum move_result r;

    printk("Going to %s (pan %.0f deg, tilt %.0f deg)\n", f->name, f->pan_deg, f->tilt_deg);

    r = move_axis(TILT_AXIS, f->tilt_deg - tilt_pos_deg, TILT_INVERT, &moved);
    tilt_pos_deg += moved; // motor degree angle for tilt degrees
    if (r != MOVE_OK) {
        return r;
    }

    r = move_axis(PAN_AXIS, f->pan_deg - pan_pos_deg, PAN_INVERT, &moved);
    pan_pos_deg += moved; // motor degree angle for pan degrees
    return r;
}

/* turn both motors on (wakes the drivers and re-sends all their settings) */
static int motors_enable(void)
{
    if (rot_axis_enable(TILT_AXIS) != 0 || rot_axis_enable(PAN_AXIS) != 0) {
        return -1;
    }
    motors_on = true;
    return 0;
}

/* turn both motors off (ENABLE pins LOW). They stop holding their position. */
static void motors_disable(void)
{
    gpio_pin_set_dt(&TILT_AXIS->ena, 0);
    gpio_pin_set_dt(&PAN_AXIS->ena, 0);
    motors_on = false;
}

/*
    find position 0 for one motor using its limit switch:
    creep toward the switch, then back off HOME_BACKOFF_DEG.
*/
static int home_axis(const struct rot_axis *axis, int home_dir, int invert)
{
    int max_steps = (int)(HOME_MAX_DEG * STEPS_PER_DEG);

    set_dir(axis, home_dir > 0, invert);
    for (int i = 0; i < max_steps; i++) {
        if (gpio_pin_get_dt(&axis->limit) == 1) {
            // found it: back off the switch, and call that 0
            set_dir(axis, home_dir < 0, invert);
            for (int j = 0; j < (int)(HOME_BACKOFF_DEG * STEPS_PER_DEG); j++) {
                one_step(axis, HOME_INTERVAL_US);
            }
            k_msleep(SETTLE_MS);
            return 0;
        }
        if (driver_fault()) {
            return -1;
        }
        one_step(axis, HOME_INTERVAL_US);
    }
    printk("%s: no limit switch found within %.0f deg\n", axis->name, HOME_MAX_DEG);
    return -1;
}

/* ================= states ================= */

static enum state state_homing(void)
{
    if (!motors_on && motors_enable() != 0) {
        report("homing failed: a motor driver didn't turn on");
        return STATE_ERROR_CRITICAL;
    }

    if (USE_LIMIT_SWITCHES) {
        if (home_axis(TILT_AXIS, TILT_HOME_DIR, TILT_INVERT) != 0 ||
            home_axis(PAN_AXIS, PAN_HOME_DIR, PAN_INVERT) != 0) {
            report("homing failed");
            return STATE_ERROR_CRITICAL;
        }
    } else {
        printk("Limit switches off: using the current position as 0\n");
    }

    pan_pos_deg = 0.0;
    tilt_pos_deg = 0.0;
    report("homed");

    if (cmd_waiting) {                  // a command arrived while we were off
        cmd_waiting = false;
        return STATE_TASK;
    }
    return STATE_IDLE;
}

static enum state state_idle(void)
{
    k_msgq_get(&cmd_q, &current_cmd, K_FOREVER);   // sleep until a command arrives

    if (!motors_on && current_cmd.type != CMD_STOP) {
        cmd_waiting = true;                         // home first, then do it
        return STATE_HOMING;
    }
    return STATE_TASK;
}

static enum state state_task(void)
{
    switch (current_cmd.type) {
    case CMD_GO_TO_FACE: {
        if (current_cmd.face < 0 || current_cmd.face >= NUM_FACES) {
            report("unknown face, ignoring");
            return STATE_TASK_COMPLETED;
        }
        enum move_result r = go_to_face(current_cmd.face);

        if (r == MOVE_FAULT) {
            report("motor driver fault during move");
            return STATE_ERROR_CRITICAL;
        }
        if (r == MOVE_LIMIT) {
            report("limit switch hit during move");
            return STATE_ERROR_CRITICAL;
        }
        printk("At %s (pan %.1f deg, tilt %.1f deg)\n",
               faces[current_cmd.face].name, pan_pos_deg, tilt_pos_deg);
        return STATE_TASK_COMPLETED;
    }
    case CMD_HOME:
        return STATE_HOMING;
    case CMD_STOP:
        return STATE_STOP_MACHINE;
    }
    return STATE_IDLE;
}

static enum state state_task_completed(void)
{
    report("task done");
    k_sem_give(&task_done_sem);         // tells whoever sent the command that it's done

    // wait for the next command, but not forever
    if (k_msgq_get(&cmd_q, &current_cmd, K_MSEC(TASK_DONE_TIMEOUT_MS)) == 0) {
        return STATE_TASK;
    }
    printk("No command for %d s\n", TASK_DONE_TIMEOUT_MS / 1000);
    return STATE_STOP_MACHINE;
}

static enum state state_error_critical(void)
{
    motors_disable();                   // stop everything straight away
    report("CRITICAL ERROR: motors off. Send HOME (or press RESET) to restart");

    // fast blink until a HOME command arrives
    while (true) {
        gpio_pin_toggle_dt(&fw_status_led);
        if (k_msgq_get(&cmd_q, &current_cmd, K_MSEC(100)) == 0) {
            if (current_cmd.type == CMD_HOME) {
                gpio_pin_set_dt(&fw_status_led, 0);
                return STATE_HOMING;
            }
            printk("In ERROR: ignoring command, waiting for HOME\n");
        }
    }
}

static enum state state_stop_machine(void)
{
    double moved;

    if (motors_on) {
        // park: tilt back to 0 first, then pan back to 0, then turn off
        move_axis(TILT_AXIS, -tilt_pos_deg, TILT_INVERT, &moved);
        tilt_pos_deg += moved;
        move_axis(PAN_AXIS, -pan_pos_deg, PAN_INVERT, &moved);
        pan_pos_deg += moved;
        motors_disable();
    }
    report("stopped: parked and motors off");
    return STATE_IDLE;
}

/* ================= test commands (TEST_MODE) ================= */

/*
    pretends to be the Main Board: sends GO_TO_FACE for each face in order,
    waits for the motor board to finish, holds TEST_PAUSE_MS, then the next face.
    LATER: delete this, and the Main Board link puts commands in cmd_q instead.
*/
static void test_commander(void *p1, void *p2, void *p3)
{
    if (!TEST_MODE) {
        return;
    }
    k_msleep(3000);                     // let everything start up first

    while (true) {
        for (int i = 0; i < NUM_FACES; i++) {
            struct motor_cmd cmd = { .type = CMD_GO_TO_FACE, .face = i };

            k_msgq_put(&cmd_q, &cmd, K_FOREVER);
            k_sem_take(&task_done_sem, K_FOREVER);   // wait until it's at the face
            k_msleep(TEST_PAUSE_MS);                 // hold while the sensors read this face
        }
    }
}

K_THREAD_DEFINE(test_tid, 1024, test_commander, NULL, NULL, NULL, 8, 0, 0);

/* ================= main ================= */

int main(void)
{
    enum state state = STATE_HOMING;
    enum state last_state = STATE_IDLE;

    gpio_pin_configure_dt(&fw_status_led, GPIO_OUTPUT_INACTIVE);

    // ARMED_MOTOR (PA10) high before anything else
    if (!gpio_is_ready_dt(&armed_motor)) setup_failed();
    gpio_pin_configure_dt(&armed_motor, GPIO_OUTPUT_ACTIVE);
    k_msleep(5);

    // set up both motors' pins (asleep, disabled). HOMING turns them on.
    if (rot_axis_setup(TILT_AXIS) != 0) setup_failed();
    if (rot_axis_setup(PAN_AXIS) != 0) setup_failed();

    printk("\n=== Motor Board FSM (limit switches %s, test mode %s) ===\n",
           USE_LIMIT_SWITCHES ? "ON" : "OFF", TEST_MODE ? "ON" : "OFF");

    while (true) {
        if (state != last_state) {
            printk("\n--> STATE: %s\n", state_names[state]);
            last_state = state;
        }

        switch (state) {
        case STATE_HOMING:         state = state_homing();         break;
        case STATE_IDLE:           state = state_idle();           break;
        case STATE_TASK:           state = state_task();           break;
        case STATE_TASK_COMPLETED: state = state_task_completed(); break;
        case STATE_ERROR_CRITICAL: state = state_error_critical(); break;
        case STATE_STOP_MACHINE:   state = state_stop_machine();   break;
        }
    }

    return 0;
}
