#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include "rot_motors.h"
#include "rot_cmd.h"
#include "rot_armed.h"
#include "../motor_pcb_can.h"     /* PAN_DONE_ID, TILT_DONE_ID, send_can_angle() */

/*
    PAN + TILT STATE MACHINE (Motor Board), based on the Main Board's FSM

    Runs as its OWN thread (rot_fsm_thread at the bottom): nothing to call from main().
    motor_pcb_can.c puts commands in rot_cmd_q, and this replies over CAN when done.

    The IMU and distance sensor run in their own threads (imu.c, distance_sensor.c).
    All the stepping (speed, ramp, homing) is in rot_motors.c. This file only
    decides WHAT the motors should do.

    CASE HOMING
        turn the motors on and find position 0 for tilt, then pan.
        limit switches connected     -> creep toward each switch, back off a little = 0
        limit switches NOT connected -> wherever the motors are now = 0
        <EXIT WHEN> homing success -> CASE IDLE (or straight to CASE TASK if a command is waiting)
                    homing fails   -> CASE ERROR (critical)

    CASE IDLE
        wait for a command in rot_cmd_q. Commands come from the Main Board over CAN
        (motor_pcb_can.c: PAN_ID / TILT_ID -> ROT_CMD_PAN_TO / ROT_CMD_TILT_TO).
        <EXIT WHEN> command given -> CASE TASK

    CASE TASK
        [COMMAND]        PAN_TO / TILT_TO + angle (from CAN), GO_TO_FACE + face, HOME, STOP
        [MOTION PLAN]    face -> target pan + tilt angles -> how far each motor moves
        [MOTION EXECUTE] rot_axis_move_deg(): tilt first, then pan
        <EXIT WHEN> move done                  -> reply PAN_DONE / TILT_DONE over CAN,
                                                  CASE TASK COMPLETED
                    limit switch / nFAULT / e-stop -> CASE ERROR (critical)

    CASE TASK COMPLETED
        report "done", then wait for another command (up to TASK_DONE_TIMEOUT_MS).
        <EXIT WHEN> new command          -> CASE TASK
                    no command for ages  -> CASE STOP MACHINE

    CASE ERROR (critical: nFAULT / limit switch / e-stop / homing failed)
        motors turned off, LED blinks fast.
        <EXIT WHEN> a HOME command -> CASE HOMING
                    (armed.c sends HOME by itself when the Main Board re-arms;
                     pressing RESET on the board also restarts at CASE HOMING)

    CASE STOP MACHINE
        move pan + tilt back to 0 (parked), then turn the motors off.
        <EXIT WHEN> parked -> CASE IDLE (the next command homes first)

    Non-critical errors (radiation) are handled by the Main Board, not here.
*/

#define PAN_AXIS             (&r2_axis)
#define TILT_AXIS            (&r1_axis)
#define TASK_DONE_TIMEOUT_MS (60 * 60 * 1000)  // 1 hour with no command -> stop machine
                                               // (a face scan takes minutes: don't park mid-scan)

/* allowed ranges, so a CAN command can never run a motor into its limit switch */
#define PAN_MIN_DEG   0       // pan HOME
#define PAN_MAX_DEG   270     // pan's limit switch is just past this
#define TILT_MIN_DEG  -90
#define TILT_MAX_DEG  90      // tilt's limit switch is just past this

/* ================= faces ================= */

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

int rot_num_faces(void)
{
    return NUM_FACES;
}

/* ================= commands (see rot_cmd.h) ================= */

K_MSGQ_DEFINE(rot_cmd_q, sizeof(struct rot_cmd), 8, 4);   // up to 8 waiting commands
K_SEM_DEFINE(rot_task_done_sem, 0, 1);                      // given every time a task finishes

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

static struct rot_cmd current_cmd;
static bool cmd_waiting = false;      // a command arrived while the motors were off
static bool motors_on = false;
static double pan_pos_deg = 0.0;      // where pan and tilt are right now
static double tilt_pos_deg = 0.0;

static const struct gpio_dt_spec fw_status_led = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);

/* ================= helpers ================= */

/* LATER: this sends the message to the Main Board. For now it just prints. */
static void report(const char *msg)
{
    printk("[PAN/TILT] %s\n", msg);
}

static void setup_failed(void)
{
    while (true) {                      // slow blink forever = setup failed
        gpio_pin_toggle_dt(&fw_status_led);
        k_msleep(500);
    }
}

/* turn both motors on. If either one fails, leave BOTH off. */
static int motors_enable(void)
{
    if (rot_axis_enable(TILT_AXIS) != 0) {
        return -1;
    }
    if (rot_axis_enable(PAN_AXIS) != 0) {
        rot_axis_disable(TILT_AXIS);    // don't leave tilt on by itself
        return -1;
    }
    motors_on = true;
    return 0;
}

/* turn both motors off. They stop holding their position. */
static void motors_disable(void)
{
    rot_axis_disable(TILT_AXIS);
    rot_axis_disable(PAN_AXIS);
    motors_on = false;
}

/* [MOTION PLAN + EXECUTE] go to a face: tilt first, then pan */
static enum rot_move_result go_to_face(int face)
{
    const struct face *f = &faces[face];
    double moved;
    enum rot_move_result r;

    printk("Going to %s (pan %.0f deg, tilt %.0f deg)\n", f->name, f->pan_deg, f->tilt_deg);
    gpio_pin_set_dt(&fw_status_led, 1);   // LED on while moving

    r = rot_axis_move_deg(TILT_AXIS, f->tilt_deg - tilt_pos_deg, &moved);
    tilt_pos_deg += moved;

    if (r == ROT_MOVE_OK) {
        r = rot_axis_move_deg(PAN_AXIS, f->pan_deg - pan_pos_deg, &moved);
        pan_pos_deg += moved;
    }

    gpio_pin_set_dt(&fw_status_led, 0);
    return r;
}

/* ================= states ================= */

static enum state state_homing(void)
{
    // always (re)enable here: after an e-stop the ENABLE pins were turned off
    // behind the state machine's back (rot_armed.c), even if motors_on still says true
    if (motors_enable() != 0) {
        report("homing failed: a motor driver didn't turn on");
        return STATE_ERROR_CRITICAL;
    }

    if (ROT_USE_LIMIT_SWITCHES) {
        if (rot_axis_home(TILT_AXIS) != 0 || rot_axis_home(PAN_AXIS) != 0) {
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
    k_msgq_get(&rot_cmd_q, &current_cmd, K_FOREVER);   // sleep until a command arrives

    if (!motors_on && current_cmd.type != ROT_CMD_STOP) {
        cmd_waiting = true;                         // home first, then do it
        return STATE_HOMING;
    }
    return STATE_TASK;
}

static enum state state_task(void)
{
    switch (current_cmd.type) {
    case ROT_CMD_GO_TO_FACE: {
        if (current_cmd.face < 0 || current_cmd.face >= NUM_FACES) {
            report("unknown face, ignoring");
            return STATE_TASK_COMPLETED;
        }
        enum rot_move_result r = go_to_face(current_cmd.face);

        if (r == ROT_MOVE_ESTOP) {
            report("E-STOP during move");
            return STATE_ERROR_CRITICAL;
        }
        if (r == ROT_MOVE_FAULT) {
            report("motor driver fault during move");
            return STATE_ERROR_CRITICAL;
        }
        if (r == ROT_MOVE_LIMIT) {
            report("limit switch hit during move");
            return STATE_ERROR_CRITICAL;
        }
        printk("At %s (pan %.1f deg, tilt %.1f deg)\n",
               faces[current_cmd.face].name, pan_pos_deg, tilt_pos_deg);
        return STATE_TASK_COMPLETED;
    }
    case ROT_CMD_PAN_TO:
    case ROT_CMD_TILT_TO: {
        bool is_pan = (current_cmd.type == ROT_CMD_PAN_TO);
        const struct rot_axis *axis = is_pan ? PAN_AXIS : TILT_AXIS;
        double *pos = is_pan ? &pan_pos_deg : &tilt_pos_deg;
        double target = current_cmd.angle;
        double moved;

        // keep the target inside the allowed range, so it never runs into a limit switch
        if (is_pan) {
            target = CLAMP(target, PAN_MIN_DEG, PAN_MAX_DEG);
        } else {
            target = CLAMP(target, TILT_MIN_DEG, TILT_MAX_DEG);
        }

        gpio_pin_set_dt(&fw_status_led, 1);                        // LED on while moving
        enum rot_move_result r = rot_axis_move_deg(axis, target - *pos, &moved);
        *pos += moved;
        gpio_pin_set_dt(&fw_status_led, 0);

        if (r == ROT_MOVE_ESTOP) {
            report("E-STOP during move");
            return STATE_ERROR_CRITICAL;
        }
        if (r == ROT_MOVE_FAULT) {
            report("motor driver fault during move");
            return STATE_ERROR_CRITICAL;
        }
        if (r == ROT_MOVE_LIMIT) {
            report("limit switch hit during move");
            return STATE_ERROR_CRITICAL;
        }

        // tell the Main Board it's done, and where it ended up
        // rounded to the nearest degree (e.g. 29.7 -> 30: the tilt moves in 0.9 deg steps)
        send_can_angle(is_pan ? PAN_DONE_ID : TILT_DONE_ID,
                       (int16_t)(*pos + (*pos >= 0 ? 0.5 : -0.5)));
        printk("%s now at %.1f deg\n", is_pan ? "Pan" : "Tilt", *pos);
        return STATE_TASK_COMPLETED;
    }
    case ROT_CMD_HOME:
        return STATE_HOMING;
    case ROT_CMD_STOP:
        return STATE_STOP_MACHINE;
    }
    return STATE_IDLE;
}

static enum state state_task_completed(void)
{
    report("task done");
    k_sem_give(&rot_task_done_sem);         // tells whoever sent the command that it's done

    // wait for the next command, but not forever
    if (k_msgq_get(&rot_cmd_q, &current_cmd, K_MSEC(TASK_DONE_TIMEOUT_MS)) == 0) {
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
        if (k_msgq_get(&rot_cmd_q, &current_cmd, K_MSEC(100)) == 0) {
            if (current_cmd.type == ROT_CMD_HOME) {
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
        rot_axis_move_deg(TILT_AXIS, -tilt_pos_deg, &moved);
        tilt_pos_deg += moved;
        rot_axis_move_deg(PAN_AXIS, -pan_pos_deg, &moved);
        pan_pos_deg += moved;
        motors_disable();
    }
    report("stopped: parked and motors off");
    return STATE_IDLE;
}

/* ================= the thread ================= */

static void rot_fsm_thread(void *p1, void *p2, void *p3)
{
    enum state state = STATE_HOMING;
    enum state last_state = STATE_IDLE;

    gpio_pin_configure_dt(&fw_status_led, GPIO_OUTPUT_INACTIVE);

    // set up both motors' pins (asleep, disabled). HOMING turns them on.
    if (rot_axis_setup(TILT_AXIS) != 0) setup_failed();
    if (rot_axis_setup(PAN_AXIS) != 0) setup_failed();

    // (CAN is started by the app's main(): motor_pcb_can_init())

    // ARMED_MOTOR (PA10) is an INPUT from the Main Board: wait until it says "armed"
    rot_armed_init();
    while (!rot_armed()) {
        printk("waiting for the Main Board to arm the motors...\n");
        k_msleep(1000);
    }

    printk("\n=== pan/tilt FSM (limit switches %s) ===\n",
           ROT_USE_LIMIT_SWITCHES ? "ON" : "OFF");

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
}

/* priority 7: the CAN receive thread (5) still gets through while a motor is stepping */
K_THREAD_DEFINE(rot_fsm_tid, 2048, rot_fsm_thread, NULL, NULL, NULL, 7, 0, 0);
