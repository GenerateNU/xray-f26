#include <stdio.h>
#include <stdint.h>

#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>

#include "xyzmotors/motors.h"
#include "xyzmotors/motion_planner.h"
#include "xyzmotors/motion_commands.h"
#include "xyzmotors/serial_conn.h"
#include "xyzmotors/raster.h"
#include "xyzmotors/diag.h"
#include "xyzmotors/motor_limit.h"      // limit switch + e-stop ISRs + flags
#include "xyzmotors/homing.h"           // home_all()

#include "main_pcb_can.h"               // Deven: CAN from the motor board (RadEye data)
#include "main_to_app.h"                // Deven: RadEye data -> app

/* ---- DEVEN'S THREADS (RadEye data: motor board --CAN--> here --USB--> app) ----
   can_rx:   CAN frames from the motor board -> rad_q
   pc_data:  rad_q -> builds a data frame -> pc_tx_q
   pc_tx:    pc_tx_q -> USB to the app
   NOT started: pc_serial_isr_init(). serial_conn owns the USB RX side (commands).
   TODO (protocol w/ Deven): pc_tx and serial_conn_reply() both write the USB port, so
   their bytes can interleave. route serial_conn_reply() through add_pc_tx_msg(). */
K_THREAD_DEFINE(can_rx,  1024, can_rx_main,                 NULL, NULL, NULL, 5, 0, 0);
K_THREAD_DEFINE(pc_data, 1024, pc_mcu_communication_thread, NULL, NULL, NULL, 5, 0, 0);
K_THREAD_DEFINE(pc_tx,   1024, pc_tx_thread,                NULL, NULL, NULL, 5, 0, 0);


#define USER_NODE DT_PATH(zephyr_user)
static const struct gpio_dt_spec fw_status_pin = GPIO_DT_SPEC_GET(USER_NODE, fwe_status_led_gpios);


/* ---- PROTOCOL PLACEHOLDERS: swap once confirmed with Deven ----
   each one is followed by the face number, e.g. "START 2\n" ... "END 2\n" */
#define MSG_FACE_START   "START"
#define MSG_FACE_END     "END"
#define MSG_HOMED        "HOMED\n"

/* send "<what> <face>\n" to the app, e.g. "END 3\n" */
static void reply_face(const char *what, int face) {
    char msg[16];
    snprintf(msg, sizeof(msg), "%s %d\n", what, face);
    serial_conn_reply(msg);
}

/* CASE TASK COMPLETED: how long to wait for a new command before shutting down */
#define TASK_DONE_TIMEOUT_MS   (60 * 60 * 1000)    // 60 minutes

#define AUTO_HOME_ON_BOOT  0     // 0 = start in IDLE (first bring-up), 1 = home at boot (normal)

/* SKIP_HOMING (single-face bring-up): 1 = never run home_all().
   - the board counts as homed from boot, so SCAN is accepted
   - HOME just powers up + replies HOMED, no motion
   - a SCAN starts from wherever the gantry is right now: JOG to the face's
     start corner first. (that spot is taken as face->start_pos, so travel_to()
     doesn't move, and the raster runs from there)
   limit switches + e-stop still stop everything. set back to 0 once homing is tested. */
#define SKIP_HOMING        1

#if SKIP_HOMING
/* "you are at this face's start corner": travel_to() then has nothing to do */
static void assume_at_face_start(const struct face *f) {
    for (int a = 0; a < AXIS_COUNT; a++) {
        stepgen_set_position(a, f->start_pos[a]);
    }
}
#endif

/* can a SCAN start right now?
   normal:      only once homed (a STOP clears homed -> app has to HOME again)
   SKIP_HOMING: homing is fake anyway, so a STOP doesn't matter: if the drivers are
                off, just power them back up. false only if that fails (e-stop pressed) */
static bool scan_ready(bool homed) {
#if SKIP_HOMING
    (void)homed;
    if (motors_powered()) {
        return true;
    }
    printk("SKIP_HOMING: drivers off (after STOP?), powering up for the scan\n");
    return power_up() == 0;
#else
    return homed;
#endif
}

/* ---- POWER-UP PACING: don't slam everything on at once ----
   (the per-axis stagger + rail settle delays live in power_up(), motors.c) */
#define BOOT_STEP_DELAY_MS     100   // pause between each boot stage (pins settle, logs readable)


/* ======================= THE STATES (our FSM) ======================= */
enum main_state {
    STATE_HOMING,           // CASE HOMING
    STATE_IDLE,             // CASE IDLE
    STATE_TASK,             // CASE TASK (scan)
    STATE_TASK_COMPLETED,   // CASE TASK COMPLETED
    STATE_ERROR,            // CASE ERROR (critical)
    STATE_STOP_MACHINE,     // CASE STOP MACHINE
};


/* any driver reporting a fault? (nFAULT is active low, so 1 = FAULT) */
static bool any_driver_fault(void) {
    return gpio_pin_get_dt(&x_axis.nfault) == 1 ||
           gpio_pin_get_dt(&y_axis.nfault) == 1 ||
           gpio_pin_get_dt(&z_axis.nfault) == 1;
}

/* anything critical while waiting? (IDLE + TASK COMPLETED)
   nFAULT only counts while powered: with motor power cut (after a STOP) the drivers can
   report undervoltage, which isn't a real fault */
static bool critical_problem(void) {
    // !motors_hw_ok(): e-stop pressed or power latch dropped, even if the ISR edge was missed
    return (motors_powered() && (any_driver_fault() || !motors_hw_ok())) ||
           limit_any_hit() || estop_triggered();
}

/* app asked to HOME. after a STOP the drivers are off: turn them back on first */
static enum main_state begin_homing(void) {
    if (motors_powered() || power_up() == 0) {
        return STATE_HOMING;
    }
    return STATE_ERROR;                     // couldn't power up (e-stop still pressed?)
}


int main(void)
{
    diag_print_reset_cause();               // DIAG: why did we last reset? (brown-out / watchdog / fault / pin)

    gpio_pin_configure_dt(&fw_status_pin, GPIO_OUTPUT_INACTIVE);
    for (int i = 0; i < 3; i++) {          // 3 quick blinks = "I just booted"
        gpio_pin_set_dt(&fw_status_pin, 1);
        k_msleep(100);
        gpio_pin_set_dt(&fw_status_pin, 0);
        k_msleep(100);
    }
    k_msleep(1000);

    /* ======================= BOOT: get everything ready ======================= */

    // step timer FIRST: safe_trigger() calls stepgen_stop(), and any setup
    // failure below calls safe_trigger()
    if (motion_planner_init() != 0) {
        return 0;
    }
    k_msleep(BOOT_STEP_DELAY_MS);

    // axis pins + SPI (drivers stay asleep and disabled here)
    if (axis_setup(&x_axis) != 0 ||
        axis_setup(&y_axis) != 0 ||
        axis_setup(&z_axis) != 0) {
        return 0;
    }
    k_msleep(BOOT_STEP_DELAY_MS);

    /*
        ISRs stay active in every state.
        used for: limit switches and e-stop. (nFAULT is polled in IDLE for now: any_driver_fault)
    */
    // limit switch ISRs: AFTER axis_setup (axis_setup configures the limit pins too)
    if (limits_init() != 0) {
        return 0;
    }
    k_msleep(BOOT_STEP_DELAY_MS);

    // motor power + axis enable (paced inside power_up)
    if (power_up() != 0) {
        return 0;
    }

    // e-stop ISR: AFTER power_up (ESTOP_STATUS is low until MOTION_EN is on)
    if (estop_init() != 0) {
        printk("ERROR! e-stop pin not ready\n");
        safe_trigger();
        return 0;
    }
    k_msleep(BOOT_STEP_DELAY_MS);

    if (serial_conn_init() != 0) {
        printk("ERROR! PC serial not ready\n");
        safe_trigger();
        return 0;
    }

    // CAN to the motor board: no RadEye data without it, but motion doesn't need it,
    // so keep going (jog / home / scan still work)
    if (main_pcb_can_init() != 0) {
        printk("WARNING! CAN setup failed: no RadEye data from the motor board\n");
    }

    enum main_state state = AUTO_HOME_ON_BOOT ? STATE_HOMING : STATE_IDLE;
    bool homed = SKIP_HOMING;               // can't scan until this is true (SKIP_HOMING: pretend we are)
    int face = 0, threshold = 0;            // the scan the app asked for
    int64_t done_since = 0;                 // when the last task finished (for the 60 min timeout)
    bool error_handled = false;             // only shut down once per error

    while (true) {
        switch (state) {

        case STATE_HOMING:
/*
    CASE HOMING
        calibrate the motors: Z --> X --> Y.
        all homed in time? no --> ERROR.

    <EXIT WHEN> HOMING SUCCESS --> CASE IDLE
*/
#if SKIP_HOMING
            printk("SKIP_HOMING: not moving, current spot is home\n");
            if (true) {
#else
            if (home_all() == 0) {
#endif
                homed = true;
                printk("HOMED\n");
                serial_conn_reply(MSG_HOMED);           // tell the app: safe to send SCAN now
                state = STATE_IDLE;
            } else {
                homed = false;
                state = STATE_ERROR;        // homing timed out (or got stopped)
            }
            break;


        case STATE_IDLE:
/*
    CASE IDLE
        wait for a command from the app.
        JOG runs right here: it's non-blocking, stepgen does it in the background.

    <EXIT WHEN> TASK GIVEN --> CASE TASK
*/
            handle_app_command();   // read ONE command (if there is one), handle it, reply OK/ERR

            // drivers off (STOP calls safe_trigger)? then the position can't be trusted
            if (!motors_powered()) {
                homed = false;
            }

            if (home_request_take()) {          // app asked to home
                state = begin_homing();
                break;
            }

            // something went wrong while sitting here? (critical)
            if (critical_problem()) {
                state = STATE_ERROR;
                break;
            }

            // did the app ask for a scan?
            if (scan_request_take(&face, &threshold)) {
                if (!scan_ready(homed)) {
                    serial_conn_reply("ERR NOT_HOMED\n");
                } else {
                    state = STATE_TASK;
                }
            }
            break;


        case STATE_TASK: {
/*
    CASE TASK
        [COMMAND PARSER] + [MOTION COMMANDS]: already done in scan_command() (motion_commands.c)
            raw serial --> structured command --> target positions (mm -> steps)
        [MOTION PLANNER] + [MOTION EXECUTOR]: motion_planner_scan()
            travel to the face's start corner, raster_build, then run each move
            through stepgen --> DRV8462s.
        multi-face: the APP sends one face per frame, so we do one face per TASK.

    <EXIT WHEN> all motion commands are executed --> CASE TASK COMPLETED
*/
            reply_face(MSG_FACE_START, face);                     // tell the app: starting this face

#if SKIP_HOMING
            assume_at_face_start(face_get(face));                 // scan from right here (no travel)
#endif

            /* point the RadEye at this face (Motor Board pan/tilt over CAN) before the X/Y/Z scan */
            if (pan_tilt_for_face(face) != 0) {
                printk("pan/tilt did not reach face %d\n", face);
            }
            int r = motion_planner_scan(face_get(face));          // STOP still works inside!

            if (r == 0) {
                reply_face(MSG_FACE_END, face);                   // face done
                done_since = k_uptime_get();
                state = STATE_TASK_COMPLETED;
            } else if (limit_any_hit() || estop_triggered()) {
                serial_conn_reply("ERR LIMIT\n");                 // limit or e-stop mid-scan = critical
                state = STATE_ERROR;
            } else {
                serial_conn_reply("ERR STOPPED\n");               // STOP / PAUSE / CANCEL from the app
                state = STATE_IDLE;     // after STOP (drivers off) IDLE clears homed -> app has to HOME
            }
            break;
        }


        case STATE_TASK_COMPLETED:
/*
    CASE TASK COMPLETED
        wait up to 60 minutes for another command from the app.

    <EXIT WHEN> either:
        1. new command from the app --> CASE TASK
        2. no command before the time limit --> CASE STOP MACHINE
*/
            handle_app_command();

            // jogging counts as activity: keep the 60 min power-down timer from firing mid-jog
            if (motion_planner_busy()) {
                done_since = k_uptime_get();
            }

            if (!motors_powered()) {            // STOP while waiting: drivers off, position lost
                homed = false;
            }

            if (home_request_take()) {          // app asked to home
                state = begin_homing();
                break;
            }

            // same safety check as IDLE: an e-stop / limit / fault here must not slip into the next scan
            if (critical_problem()) {
                state = STATE_ERROR;
                break;
            }

            if (scan_request_take(&face, &threshold)) {
                if (!scan_ready(homed)) {
                    serial_conn_reply("ERR NOT_HOMED\n");
                    state = STATE_IDLE;                                   // stopped in between: HOME first
                } else {
                    state = STATE_TASK;                                   // 1. new command -> CASE TASK
                }
            } else if (k_uptime_get() - done_since > TASK_DONE_TIMEOUT_MS) {
                state = STATE_STOP_MACHINE;                               // 2. timed out -> CASE STOP MACHINE
            }
            break;


        case STATE_ERROR:
/*
    CASE ERROR
        CASE CRITICAL (e-stop / limit switch / nFAULT)
            shut down + notify the user.
            <EXIT WHEN> user hits REHOME (HOME command) --> CASE HOMING

        CASE NON-CRITICAL (radiation)
            not shut down, user is notified.
            <EXIT WHEN> problem area is rescanned and normal --> CASE TASK
*/
            // CASE CRITICAL: shut down + tell the app (only once)
            if (!error_handled) {
                safe_trigger();
                pan_tilt_estop();                       // stop pan + tilt on the Motor Board too (CAN)
                serial_conn_reply("ERR CRITICAL\n");
                homed = false;
                error_handled = true;
            }

            handle_app_command();                       // listen for HOME (the REHOME button)
            if (home_request_take()) {
                estop_clear();                          // forget the old e-stop
                limit_clear(AXIS_X);
                limit_clear(AXIS_Y);
                limit_clear(AXIS_Z);
                if (power_up() == 0) {                  // drivers were off: turn them back on
                    error_handled = false;              // ready for the next error
                    state = STATE_HOMING;
                }
                break;
            }
            // TODO: CASE NON-CRITICAL (radiation) is Deven's side, not handled here yet
            gpio_pin_toggle_dt(&fw_status_pin);         // fast blink = error
            k_msleep(100);
            break;


        case STATE_STOP_MACHINE:
/*
    CASE STOP MACHINE
        lower motor Z and shut the power down.
*/
            // TODO: lower Z (needs the "down" direction + a safe distance) before powering off
            safe_trigger();
            homed = false;                          // motors off = position can't be trusted anymore
            printk("STOP MACHINE: powered down\n");

            // park here until the app asks for something again
            jog_allow_wake(true);                   // a JOG here powers back up (only from this state)
            while (true) {
                handle_app_command();
                if (motors_powered()) {             // a JOG woke us up: go jog from IDLE
                    state = STATE_IDLE;             // homed stays false: SCAN still needs HOME (unless SKIP_HOMING)
                    break;
                }
                if (scan_request_take(&face, &threshold) || home_request_take()) {
                    state = (power_up() == 0) ? STATE_HOMING   // woke up: re-home before scanning
                                              : STATE_ERROR;
                    break;
                }
                k_msleep(10);
            }
            jog_allow_wake(false);
            // TODO: remember the requested face, so it scans right after re-homing
            break;
        }

        motion_planner_idle_tick();     // nothing moved for a while? release X/Y (see motors_rest)
        k_msleep(10);
    }
}
