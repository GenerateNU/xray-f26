// #include <stdio.h>
#include <zephyr/kernel.h>

#include "xyzmotors/motors.h"
#include "xyzmotors/motion_planner.h"
#include "xyzmotors/serial_conn.h"
#include "xyzmotors/raster.h"
//#include "xyzmotors/stepgen.h"
#include "xyzmotors/serial_conn.h"
#include "xyzmotors/motion_commands.h"
#include "xyzmotors/diag.h"
#include "xyzmotors/motor_limit.h"      // NEW: limit switch ISR + flags
#include "xyzmotors/homing.h"      // NEW: home_axis()

#include <stdio.h>
#include <stdint.h>

// zephyr/device.h is included eventually through kernel.h
#include <zephyr/drivers/gpio.h>


#define USER_NODE DT_PATH(zephyr_user)
static const struct gpio_dt_spec fw_status_pin = GPIO_DT_SPEC_GET(USER_NODE, fwe_status_led_gpios);


/* ---- PROTOCOL PLACEHOLDERS: swap once confirmed with Deven ---- */
#define MSG_FACE_START   "START\n"
#define MSG_FACE_END     "END\n"

/* CASE TASK COMPLETED: how long to wait for a new command before shutting down */
#define TASK_DONE_TIMEOUT_MS   (2 * 60 * 1000)     // 2 minutes


/* ======================= THE STATES (our FSM) ======================= */
enum main_state {
    STATE_HOMING,           // CASE HOMING
    STATE_IDLE,             // CASE IDLE
    STATE_TASK,             // CASE TASK (scan)
    STATE_TASK_COMPLETED,   // CASE TASK COMPLETED
    STATE_ERROR,            // CASE ERROR (critical)
    STATE_STOP_MACHINE,     // CASE STOP MACHINE
};


/* motor power + enable all 3 axes. used at boot, and again to wake up after STOP MACHINE */
static int power_up(void) {
    //motor power
    if (motor_power() != 0) return -1;

    //axis enable
    if (axis_enable(&x_axis) != 0) {
        return -1;
    }
    if (axis_enable(&y_axis) != 0) {
        return -1;
    }
    if (axis_enable(&z_axis) != 0) {
        return -1;
    }
    return 0;
}

/* calibrate from the zmotor --> x motor --> y motor (Z first, lifts the sensor out of the way).
   TODO: becomes home_all() in homing.c (Step 4) */
static int run_homing(void) {
    if (home_axis(AXIS_Z) != 0) return -1;
    if (home_axis(AXIS_X) != 0) return -1;
    if (home_axis(AXIS_Y) != 0) return -1;
    return 0;
}

/* any driver reporting a fault? (nFAULT is active low, so 1 = FAULT) */
static bool any_driver_fault(void) {
    return gpio_pin_get_dt(&x_axis.nfault) == 1 ||
           gpio_pin_get_dt(&y_axis.nfault) == 1 ||
           gpio_pin_get_dt(&z_axis.nfault) == 1;
}


int main(void)
{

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

    //axis setup

    if (axis_setup(&x_axis) != 0) {
        return 0;
    }
    if (axis_setup(&y_axis) != 0) {
        return 0;
    }
    if (axis_setup(&z_axis) != 0) {
        return 0;
    }

/*
    ISRs: 
        ISRs will be active thorughout the code and will be alive in any part of the states. 
        used for: limit switches, e-stop, and nfault handling 
*/
    // limit switch ISRs: AFTER axis_setup (axis_setup configures the limit pins too)
    if (limits_init() != 0) {
        return 0;
    }
    // TODO: e-stop ISR (estop_init) goes here once it's written
    // TODO: nFAULT is polled in IDLE for now (any_driver_fault)

    // motor power + axis enable
    if (power_up() != 0) {
        return 0;
    }

    if (serial_conn_init() != 0) {
        printk("ERROR! PC serial not ready\n");
        safe_trigger();
        return 0;
    }

    // char cmd[SERIAL_CONN_LINE_MAX];   // not needed anymore: handle_app_command() has its own

    enum main_state state = STATE_HOMING;   // first thing after boot: home
    bool homed = false;                     // can't scan until this is true
    int face = 0, threshold = 0;            // the scan the app asked for
    int64_t done_since = 0;                 // when the last task finished (for the 2 min timeout)
    bool error_handled = false;             // only shut down once per error

    while (true) {
        switch (state) {

        case STATE_HOMING:
/*
    CASE HOMING 
        we begin the homing state, where we calibrate our motors. 
        calibrate from the zmotor --> x motor --> y motor.

        check: are all the motors homed in n time? 
            no? ERROR. 
        
    <EXIT WHEN> HOMING SUCCESS --> CASE IDLE
*/
            if (run_homing() == 0) {
                homed = true;
                printk("HOMED\n");
                state = STATE_IDLE;
            } else {
                homed = false;
                state = STATE_ERROR;        // homing timed out (or got stopped)
            }
            break;


        case STATE_IDLE:
/*
    CASE IDLE
    we wait until we are given an command from the app 
    we will be using an ISR to look out for a command from the app. 

    <EXIT WHEN> TASK GIVEN --> CASE TASK 
*/
            handle_app_command();   // read ONE command from the app (if there is one), handle it, and reply OK/ERR
                                    // (JOG runs right here: it's non-blocking, stepgen does it in the background)

            // something went wrong while sitting here? (critical)
            if (any_driver_fault() || limit_any_hit()) {
                state = STATE_ERROR;
                break;
            }

            // did the app ask for a scan?
            if (scan_request_take(&face, &threshold)) {
                if (!homed) {
                    serial_conn_reply("ERR NOT_HOMED\n");
                } else {
                    state = STATE_TASK;
                }
            }
            break;


        case STATE_TASK: {
/*
    CASE TASK
        CASE SCAN/JOG:  
            [COMMAND PARSER]
                turns raw serial messages into strucutred formats: 
                    SCAN: 
                        SCAN + face list
                    JOG: 
                        JOG + axis/direction

            <EXIT WHEN> all messages are turned into a structured format --> MOTION COMMANDS

    [MOTION COMAMNDS]: BOOTING UP MOTIONS

                SCAN: 
                    turns the structured command into target positions (mm -> steps).
                    
                JOG: 
                    this part translates arrow keys --> movement of the motors 

            <EXIT WHEN> all motion commands are clarified --> MOTION PLANNER

            [MOTION PLANNER] 
                SCAN: 
                    takes in the return values from the motion commands are fed into the motion planner. 
                    Uses that info + raster sweep to complete the scans. 
                    FOR MULTIPLE FACES SCAN: calculates the order of the faces that needs to be scanned. 
                    ALSO, coordiantes multi-axis scans 

JOG: 
    simple single axis movement corresponding to the commands given from the app.
            
            <EXIT WHEN> there is a full & complete motion plan for the motors --> MOTION EXECUTOR
                    

            [MOTION EXECUTOR]
                SCAN & JOG: 
                    takes in the return values from the motion planner and actually executes the motion.
                    configures the DRV8462 at startup, sends commands to the zephyr's built in stepper motor api that sends the signals to
                    our motor drivers. 

            <EXIT WHEN> all motion commands are executed --> CASE TASK COMPLETED
*/
            // [COMMAND PARSER] + [MOTION COMMANDS] already happened in scan_command() (motion_commands.c).
            // [MOTION PLANNER] + [MOTION EXECUTOR] = motion_planner_scan(): raster_build -> run each move.
            // (multi-face: the APP sends one face per frame, so we do one face per TASK)
            // TODO: travel move to the face's start corner before scanning

            serial_conn_reply(MSG_FACE_START);                    // tell the app: starting this face

            int r = motion_planner_scan(face_get(face));          // STOP still works inside!

            if (r == 0) {
                serial_conn_reply(MSG_FACE_END);                  // face done
                done_since = k_uptime_get();
                state = STATE_TASK_COMPLETED;
            } else if (limit_any_hit()) {   // TODO: never reached yet, a limit mid-scan returns r == 0 (see TODO in motor_limit.c)
                serial_conn_reply("ERR LIMIT\n");                 // hit a limit mid-scan = critical
                state = STATE_ERROR;
            } else {
                serial_conn_reply("ERR STOPPED\n");               // STOP / PAUSE / CANCEL from the app
                // TODO: STOP also calls safe_trigger() (drivers off) -> should re-power + re-home after
                state = STATE_IDLE;
            }
            break;
        }


        case STATE_TASK_COMPLETED:
/*
        CASE TASK COMPLETED
            we set a time limit (2 minutes) and poll to make sure that we don't get any additional commands from the app. 
        
        <EXIT WHEN> either: 
            1. we get a new command from the app --> CASE TASK
            2. we don't get any new commands from the app after time limit--> CASE STOP MACHINE
*/
            handle_app_command();

            if (scan_request_take(&face, &threshold)) {
                state = STATE_TASK;                                       // 1. new command -> CASE TASK
            } else if (k_uptime_get() - done_since > TASK_DONE_TIMEOUT_MS) {
                state = STATE_STOP_MACHINE;                               // 2. timed out -> CASE STOP MACHINE
            }
            break;


        case STATE_ERROR:
/*
        CASE ERROR 
            split into 2 seperate conditions
                CASE CRITICAL
                (e-stop/limit switch/nfault)
                    machine is shut down and the user is notified of the error.
                
                <EXIT WHEN> user does a full reset --> CASE HOMING
                
                CASE NON-CRITICAL
                (radiation)
                    machine is not shut down, but the user is notified of the error.
                
                <EXIT WHEN> problamtic area is rescanned, and is normal --> CASE TASk
*/
            // CASE CRITICAL: shut down + tell the app (only once)
            if (!error_handled) {
                safe_trigger();
                serial_conn_reply("ERR CRITICAL\n");
                homed = false;
                error_handled = true;
            }
            // <EXIT WHEN> user does a full reset: for now that's a board reset (reboot -> boot -> CASE HOMING)
            // TODO: a REHOME command from the app -> power_up() + STATE_HOMING
            // TODO: CASE NON-CRITICAL (radiation) is Deven's side, not handled here yet
            gpio_pin_toggle_dt(&fw_status_pin);     // fast blink = error
            k_msleep(100);
            break;


        case STATE_STOP_MACHINE:
/*
        CASE STOP MACHINE
            motor z is lowered down and the power is shut down 
*/
            // TODO: lower Z (needs the "down" direction + a safe distance) before powering off
            safe_trigger();
            homed = false;                          // motors off = position can't be trusted anymore
            printk("STOP MACHINE: powered down\n");

            // park here until the app asks for something again
            while (true) {
                handle_app_command();
                if (scan_request_take(&face, &threshold)) {
                    if (power_up() == 0) {
                        state = STATE_HOMING;       // woke up: re-home before scanning
                    } else {
                        state = STATE_ERROR;
                    }
                    break;
                }
                k_msleep(10);
            }
            // TODO: remember the requested face, so it scans right after re-homing
            break;
        }

        k_msleep(10);
    }


    

/*


    MOTOR MOVEMEBT CODE: 
    while (true) {
        if (gpio_pin_get_dt(&z_axis.nfault) == 1) {   // driver says FAULT
            gpio_pin_toggle_dt(&fw_status_pin);
            k_msleep(100);                            // fast blink = fault
            continue;                                 // skip moving, check again
        }

        axis_move(&z_axis, 1600, 1, 500);  //move 2 rev direciton 1 in 500us steps
        gpio_pin_set_dt(&fw_status_pin, 1); // blink 
        k_msleep(250);
        axis_move(&z_axis, 1600, 0, 500);
        gpio_pin_set_dt(&fw_status_pin, 0); 
        k_msleep(250);

}
}


*/

   
    
}