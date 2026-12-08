#include "motion_commands.h"
#include <zephyr/kernel.h>

#include <errno.h>
#include <stdio.h>
#include <string.h>

#include "motors.h"
#include "raster.h"
#include "motion_planner.h"
#include "serial_conn.h"      // top of motion_commands.c (for serial_conn_get_command / reply)



#define STX_BYTE 0x02                              // for the checksum

static volatile bool scan_requested      = false;
static volatile int  requested_face      = 0;
static volatile int  requested_threshold = 0;

static volatile bool home_requested = false;

/* true only while parked in STOP MACHINE (the 60 min "nothing happened" power-down).
   then a JOG may power the drivers back up. after a STOP / e-stop / error it stays false,
   so those still need HOME */
static bool jog_can_wake = false;

void jog_allow_wake(bool allow) {
    jog_can_wake = allow;
}



/* letter from the app --> axis index for the motion planner. -1 = not a real axis */
static int axis_from_letter(char c) {
    switch (c) {
        case 'X': return AXIS_X;
        case 'Y': return AXIS_Y;
        case 'Z': return AXIS_Z;
        default:  return -1;
    }
}


int control_command(const char *line) {

    // STOP: exact match?
    if (strcmp(line, "STOP") == 0) {
        motion_planner_stop();     // raise the stop flag → the scan ends
        safe_trigger();            // then shut everything off
        return 0;
    }
    

    if (strcmp(line, "HOME") == 0) {
        if (motion_planner_busy()) {
            return -1;                      // don't home mid-move or mid-scan → ERR
        }
        home_requested = true;            // flag for main
        return 0;                           // → OK
    }



    if (strcmp(line, "PAUSE") == 0) {
        motion_planner_stop();              // stop any running move (motors stay powered)
        return 0;
    }

    if (strcmp(line, "CANCEL") == 0) {
        motion_planner_stop();
        scan_requested = false;      // ← add this
        return 0;
    }


    if (strcmp(line, "RESUME") == 0) {
        // TODO: continue the scan, once the scan executor exists
        //check if the status of the motors (estop released/)
        // turn on the motor movement
    
        return 0;
    }

    printk("ERR UNKNOWN_CMD\n");
    return -1;
}

/* is this line a SCAN command? ("SCAN " + args) */
 bool is_scan_command(const char *line) {
        return strncmp(line, "SCAN ", 5) == 0;
    }
/* SCAN <threshold> <face> <checksum>   e.g. "SCAN 2 5 9" (placeholder format) */
int scan_command(const char *line) {
    int threshold, face, checksum;

    if (sscanf(line, "SCAN %d %d %d", &threshold, &face, &checksum) != 3) {
        printk("ERR BAD_SCAN_FORMAT\n");
        return -1;
    }
    if (((STX_BYTE + threshold + face) & 0xFF) != checksum) {
        printk("ERR BAD_CHECKSUM\n");
        return -1;                          // → NAK
    }
    if (face_get(face) == NULL) {
        printk("ERR BAD_FACE\n");
        return -1;
    }
    if (motion_planner_busy() || scan_requested) {
        printk("ERR BUSY\n");
        return -1;
    }

    requested_face      = face;
    requested_threshold = threshold;
    scan_requested      = true;           // flag for main
    printk("OK SCAN\n");
    return 0;                               // → ACK
}



/* is this line a JOG command? ("JOG " + args) */
bool is_jog_command(const char *line) {
    return strncmp(line, "JOG ", 4) == 0;
}


/* JOG <axis> <dir> <steps>   e.g. "JOG X 1 400" */
int jog_command(const char *line) {

    // JOG: try to read the 3 parts out of the line
    char axis_letter;
    int  dir;
    int  steps;

    if (sscanf(line, "JOG %c %d %d", &axis_letter, &dir, &steps) != 3) { //pulls values out of the string and puts them into the variables
        printk("ERR BAD_JOG_FORMAT\n");
        return -1;
    }

    if ((dir != 0 && dir != 1) || steps <= 0) {
        printk("ERR BAD_ARGS\n");
        return -1;
    }

    int axis = axis_from_letter(axis_letter);
    if (axis < 0) {
        printk("ERR BAD_AXIS\n");
        return -1;
    }

    // hand it to the motion planner. returns right away, the move runs in the background
    int ret = motion_planner_jog((enum axis_id)axis, dir, (uint32_t)steps);
    if (ret == -EPERM && jog_can_wake && !motors_powered()) {
        // powered down by the idle timeout (not a STOP / error): wake up and try again.
        // power_up() checks the e-stop + latch itself and refuses if they're not OK
        printk("JOG: waking up from STOP MACHINE\n");
        if (power_up() == 0) {
            ret = motion_planner_jog((enum axis_id)axis, dir, (uint32_t)steps);
        }
    }
    if (ret == -EBUSY) {
        printk("ERR BUSY\n");               // already moving, send STOP or wait
        return -1;
    }
    if (ret == -EPERM) {
        printk("ERR NOT_POWERED\n");        // drivers off (after STOP / error / e-stop): send HOME
        return -1;
    }
    if (ret != 0) {
        printk("ERR JOG_REJECTED (%d)\n", ret);
        return -1;
    }

    printk("OK JOG\n");                     // move STARTED (not finished)
    return 0;
}

bool scan_request_take(int *face, int *threshold) {
    if (!scan_requested) {
        return false;
    }
    *face      = requested_face;
    *threshold = requested_threshold;
    scan_requested = false;                 // clear it, so it only runs once
    return true;
}

bool home_request_take(void) {
    if (!home_requested) {
        return false;                      // nothing waiting
    }
    home_requested = false;                // clear it, so it only runs once
    return true;
}


/* read ONE command from the app (if there is one), handle it, and reply OK/ERR */
void handle_app_command(void) {

    char cmd[SERIAL_CONN_LINE_MAX];
    if (!serial_conn_get_command(cmd, sizeof(cmd))) {
        return;                                  // nothing new → do nothing
    }

    int result;
    if (is_jog_command(cmd)) {
        result = jog_command(cmd);
    } else if (is_scan_command(cmd)) {
        result = scan_command(cmd);
    } else {
        result = control_command(cmd);                    // STOP / PAUSE / CANCEL / RESUME
    }

    serial_conn_reply(result == 0 ? "OK\n" : "ERR\n");
}
