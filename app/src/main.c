#include <stdio.h>
#include <stdint.h>
#include <errno.h>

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
#include "xyzmotors/run_mode.h"         // RUN_MODE: JOGGING / PRE-ASSEMBLE / ASSEMBLE (sets SKIP_HOMING)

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
#define MSG_PROGRESS     "PROGRESS"    // "PROGRESS <faces done> <faces total>\n", after every END
#define MSG_DONE         "DONE\n"      // the whole SCAN (every face in it) finished

/* send "<what> <face>\n" to the app, e.g. "END 3\n" */
static void reply_face(const char *what, int face) {
    char msg[16];
    snprintf(msg, sizeof(msg), "%s %d\n", what, face);
    serial_conn_reply(msg);
}

/* send "PROGRESS <done> <total>\n", e.g. "PROGRESS 2 5\n" */
static void reply_progress(int done, int total) {
    char msg[24];
    snprintf(msg, sizeof(msg), "%s %d %d\n", MSG_PROGRESS, done, total);
    serial_conn_reply(msg);
}

/* dis for da multi-face scan to make sure that the motors chill out between moving faces. 
all the safety stuff should still .. work?  */
#define FACE_REST_MS           5000     // 5 seconds

/* CASE TASK COMPLETED: how long to wait for a new command before shutting down */
#define TASK_DONE_TIMEOUT_MS   (60 * 60 * 1000)    // 60 minutes

#define AUTO_HOME_ON_BOOT  0     // 0 = start in IDLE (first bring-up), 1 = home at boot (normal)

/* SKIP_HOMING now comes from RUN_MODE (xyzmotors/run_mode.h): 1 in MODE_JOGGING.
   SKIP_HOMING 1 = never run home_all():
   - the board counts as homed from boot, so SCAN is accepted
   - HOME just powers up + replies HOMED, no motion
   - a SCAN starts from wherever the gantry is right now: JOG to the face's
     start corner first. (that spot is taken as face->start_pos, so travel_to()
     doesn't move, and the raster runs from there)
   limit switches + e-stop still stop everything. */

#if SKIP_HOMING
/* "you are at this face's start corner": travel_to() then has nothing to do */
static void assume_at_face_start(const struct face *f) {
    for (int a = 0; a < AXIS_COUNT; a++) {
        motion_planner_set_coord(a, f->start_pos[a]);     // scan coordinates (+ = away from the switch)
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
#define BOOT_POWER_RETRY_MS    1000  // boot: wait this long between motor power-up tries
#define BOOT_POWER_WAIT_MS     10000 // boot: give up retrying after this long -> ERROR (app sends HOME)


/* ======================= THE STATES (our FSM) ======================= */
enum main_state {
    STATE_HOMING,           // CASE HOMING
    STATE_IDLE,             // CASE IDLE
    STATE_TASK,             // CASE TASK (scan ONE face of the job)
    STATE_FACE_REST,        // CASE FACE REST (between two faces of a multi-face scan)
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

/* anything critical while waiting? (IDLE + TASK COMPLETED). a limit switch is NOT critical anymore:
   its ISR just stops the move (see report_limit_hits).
   nFAULT only counts while powered: with motor power cut (after a STOP) the drivers can
   report undervoltage, which isn't a real fault */
static bool critical_problem(void) {
    // !motors_hw_ok(): e-stop pressed or power latch dropped, even if the ISR edge was missed
    return (motors_powered() && (any_driver_fault() || !motors_hw_ok())) ||
           estop_triggered();
}

/* tell the app why power_up() failed (HOME from ERROR) */
static void reply_power_fail(int r) {
    if (r == POWER_ERR_ESTOP) {
        serial_conn_reply("ERR ESTOP_PRESSED\n");     // release the e-stop, then HOME again
    } else if (r == POWER_ERR_ARM) {
        serial_conn_reply("ERR NO_MOTOR_POWER\n");    // power latch didn't turn on: motor supply?
    } else if (r == POWER_ERR_DRIVER) {
        serial_conn_reply("ERR DRIVER_FAULT\n");
    } else {
        serial_conn_reply("ERR POWER_FAILED\n");
    }
}

/* a limit switch fired (its ISR already stopped the move):
   1. tell the app which one ("LIMIT X")
   2. stand still LIMIT_PAUSE_MS
   3. nudge that axis LIMIT_NUDGE_MM away from its switch
   4. back to normal: no ERROR, motors stay on, the next jog goes either way.
   commands that arrive meanwhile wait (one is kept) and run right after */
static void report_limit_hits(void) {
    for (int a = 0; a < AXIS_COUNT; a++) {
        if (!limit_is_hit(a)) {
            continue;
        }
        char msg[16];
        snprintf(msg, sizeof(msg), "LIMIT %c\n", "XYZ"[a]);
        serial_conn_reply(msg);
        printk("LIMIT %c: stopped, waiting %d ms, then nudging %d mm away\n",
               "XYZ"[a], LIMIT_PAUSE_MS, (int)LIMIT_NUDGE_MM);
        limit_clear(a);                     // BEFORE the nudge, or the nudge looks "stopped"

        k_msleep(LIMIT_PAUSE_MS);
        if (motors_powered() && !estop_triggered()) {
            if (motion_planner_nudge_away(a, LIMIT_NUDGE_MM) != 0) {
                printk("LIMIT %c: nudge didn't finish\n", "XYZ"[a]);
            }
        }
    }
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
    commands_set_boot_cause(diag_print_reset_cause());   // DIAG: why did we last reset? debug UART now, app gets "BOOT <cause>" on its first command
    printk("RUN MODE: %s\n", RUN_MODE_NAME);  // JOGGING / PRE-ASSEMBLE / ASSEMBLE (run_mode.h)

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

    // app serial BEFORE motor power, so the USB link works even while we wait for power below
    if (serial_conn_init() != 0) {
        printk("ERROR! PC serial not ready\n");
        return 0;
    }

    /* motor power + axis enable (paced inside power_up).
       after the board has been off a while, the motor supply comes up slower than the MCU
       (caps fully drained), or the e-stop is still pressed. so: retry for up to
       BOOT_POWER_WAIT_MS (status LED: 2 blinks per try). still failing after that (e-stop
       pressed, motor supply off, a driver missing / faulted)? DON'T hang: start the main loop
       in ERROR, so the app can still talk to the board. it gets the reason + ERR CRITICAL, and
       sends HOME once the problem is fixed. nothing moves: coils stay off until a command */
    int boot_power;
    int power_tries = 0;
    int64_t power_deadline = k_uptime_get() + BOOT_POWER_WAIT_MS;
    while ((boot_power = power_up()) != 0) {
        power_tries++;
        if (k_uptime_get() >= power_deadline) {
            printk("BOOT: motor power still not ready after %d tries (%d): starting in ERROR, "
                   "fix it then send HOME\n", power_tries, boot_power);
            break;
        }
        printk("BOOT: motor power not ready (try %d, %d): check motor supply + e-stop, retrying\n",
               power_tries, boot_power);
        for (int i = 0; i < 2; i++) {
            gpio_pin_set_dt(&fw_status_pin, 1);
            k_msleep(100);
            gpio_pin_set_dt(&fw_status_pin, 0);
            k_msleep(100);
        }
        k_msleep(BOOT_POWER_RETRY_MS);
    }
    if (boot_power == 0 && power_tries > 0) {
        printk("BOOT: motor power up after %d retries\n", power_tries);
    }

    // e-stop ISR: set up even if power failed (its ISR ignores everything while the motors are off).
    // ESTOP_STATUS is low until MOTION_EN is on, so it only arms for real after a good power_up
    if (estop_init() != 0) {
        printk("ERROR! e-stop pin not ready\n");
        safe_trigger();
        return 0;
    }
    k_msleep(BOOT_STEP_DELAY_MS);

    // CAN to the motor board: no RadEye data without it, but motion doesn't need it,
    // so keep going (jog / home / scan still work)
    if (main_pcb_can_init() != 0) {
        printk("WARNING! CAN setup failed: no RadEye data from the motor board\n");
    }

    enum main_state state = AUTO_HOME_ON_BOOT ? STATE_HOMING : STATE_IDLE;
    if (boot_power != 0) {
        reply_power_fail(boot_power);       // e.g. ERR ESTOP_PRESSED / ERR NO_MOTOR_POWER / ERR DRIVER_FAULT
        state = STATE_ERROR;                // -> ERR CRITICAL, fast blink. app: fix it, then HOME
    }
    bool homed = SKIP_HOMING;               // can't scan until this is true (SKIP_HOMING: pretend we are)
    struct scan_job job = { 0 };            // robot is employed but im not...
    int job_index = 0;                      // which face of the job is next (0 = first)
    int64_t rest_until = 0;                 // FACE REST: when the next face may start
    int64_t done_since = 0;                 // when the last task finished (for the 60 min timeout)
    bool error_handled = false;             // man handle that error

    while (true) {
        // what the command parser may accept right now:
        //   ONLY one j*b at a time 
        commands_set_gates(state == STATE_IDLE || state == STATE_TASK_COMPLETED,
                           state == STATE_TASK || state == STATE_FACE_REST);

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
            if (scan_request_take(&job)) {
                if (!scan_ready(homed)) {
                    serial_conn_reply("ERR NOT_HOMED\n");
                } else {
                    job_index = 0;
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
        multi-face: one SCAN can hold up to 5 faces. ONE face per TASK, then
            FACE REST, then the next face (TASK again), until the job is done.
        app sees, per face:  START <face>, END <face>, PROGRESS <done> <total>
                  at the end: DONE

    <EXIT WHEN> last face of the job is done --> CASE TASK COMPLETED
                more faces left                --> CASE FACE REST
*/
            int face = job.faces[job_index];
            reply_face(MSG_FACE_START, face);                     // tell the app: starting this face

#if SKIP_HOMING
            // scan the FIRST face from right here (no travel). later faces are reached with
            // travel_to(), counted from that first corner (position tracking keeps running)
            if (job_index == 0) {
                assume_at_face_start(face_get(face));
            }
#endif

#if RUN_MODE == MODE_PRE_ASSEMBLE
            // Z isn't homed here: its height is set by JOGGING. wherever Z is when the scan starts
            // counts as the face's start height, so travel_to() leaves Z where it is, and later
            // faces come back to this same height (Z step-overs are counted from it)
            if (job_index == 0) {
                motion_planner_set_coord(AXIS_Z, face_get(face)->start_pos[AXIS_Z]);
            }
#endif

            int r = motion_planner_scan(face_get(face));          // STOP still works inside!

            if (r == 0) {
                reply_face(MSG_FACE_END, face);                   // face done
                job_index++;
                reply_progress(job_index, job.count);             // app updates its progress bar

                if (job_index < job.count) {
                    printk("face %d done, resting %d ms before face %d\n",
                           face, FACE_REST_MS, job.faces[job_index]);
                    rest_until = k_uptime_get() + FACE_REST_MS;
                    state = STATE_FACE_REST;                      // more faces: rest first
                } else {
                    serial_conn_reply(MSG_DONE);                  // whole scan done
                    done_since = k_uptime_get();
                    state = STATE_TASK_COMPLETED;
                }
            } else if (estop_triggered()) {
                serial_conn_reply("ERR LIMIT\n");                 // e-stop mid-scan = critical (app: "limit or e-stop")
                state = STATE_ERROR;
            } else if (limit_any_hit()) {
                report_limit_hits();                              // "LIMIT X": the switch stopped the scan
                serial_conn_reply("ERR STOPPED\n");               // scan over, motors stay on, jog away + SCAN again
                state = STATE_IDLE;
            } else if (r == -EACCES || r == -EDOM) {
                // a move was refused BEFORE it started (idk some shit like toward a pressed switch / past the
                // soft limit): nothing hit anything, motors still on. the face's corner or size
                // doesn't fit where the gantry is: fix the face / JOG away, then SCAN again
                serial_conn_reply("ERR REFUSED\n");
                state = STATE_IDLE;
            } else {
                serial_conn_reply("ERR STOPPED\n");               // STOP / PAUSE / CANCEL from the app
                state = STATE_IDLE;     // after STOP (drivers off) IDLE clears homed -> app has to HOME
            }                           // (either way the faces left in the job are dropped)
            break;
        }


        case STATE_FACE_REST:
/*
    CASE FACE REST
        between two faces of a multi-face scan: wait FACE_REST_MS so the motors can
        cool down (every axis releases after 1 s without steps, see motion_planner_idle_tick).
        keep listening (STOP / PAUSE / CANCEL) and keep the safety checks running.

    <EXIT WHEN> rest is over                 --> CASE TASK (next face)
                STOP / PAUSE / CANCEL        --> CASE IDLE (rest of the job dropped)
                e-stop / limit / fault       --> CASE ERROR
*/
            handle_app_command();

            if (critical_problem()) {
                state = STATE_ERROR;
                break;
            }

            if (motion_planner_stop_requested() || !motors_powered()) {
                serial_conn_reply("ERR STOPPED\n");                // same as a stop mid-face
                state = STATE_IDLE;
                break;
            }

            if (k_uptime_get() >= rest_until) {
                state = STATE_TASK;                                 // next face
            }
            break;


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

            if (scan_request_take(&job)) {
                if (!scan_ready(homed)) {
                    serial_conn_reply("ERR NOT_HOMED\n");
                    state = STATE_IDLE;                                   // stopped in between: HOME first
                } else {
                    job_index = 0;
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
                bool estop = estop_triggered() || (motors_powered() && !motors_hw_ok());


                safe_trigger();
                if (estop) {
                    serial_conn_reply("ERR ESTOP\n");                // release it, then HOME
                }
                serial_conn_reply("ERR CRITICAL\n");
                homed = false;
                error_handled = true;
            }

            /* the app gets out of ERROR with HOME: it checks the e-stop is really released,
               powers back up, then homes (JOGGING: fake, nothing moves) -> "HOMED".
               e-stop still pressed -> "ERR ESTOP_PRESSED", stays in ERROR */
            handle_app_command();
            if (home_request_take()) {
                estop_clear();                          // forget the old e-stop (power_up re-checks the pin)
                limit_clear(AXIS_X);
                limit_clear(AXIS_Y);
                limit_clear(AXIS_Z);
                int p = power_up();                     // drivers were off: turn them back on
                if (p == 0) {
                    error_handled = false;              // ready for the next error
                    state = STATE_HOMING;
                } else {
                    reply_power_fail(p);                // e.g. ERR ESTOP_PRESSED: still in ERROR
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
                // SCAN gets ERR here (commands_set_gates): the app sends HOME, waits for HOMED,
                // then sends the SCAN again
                if (home_request_take()) {
                    state = (power_up() == 0) ? STATE_HOMING   // woke up: re-home before scanning
                                              : STATE_ERROR;
                    break;
                }
                k_msleep(10);
            }
            jog_allow_wake(false);
            break;
        }

        report_limit_hits();            // a switch stopped a move? "LIMIT X" to the app, then forget it
        motion_planner_idle_tick();     // nothing moved for a while? release X/Y (see motors_rest)
        limit_report_changes();         // a switch changed? "SWITCH X HIGH PRESSED" to the app
        k_msleep(10);
    }
}
