#include "motion_commands.h"
#include <zephyr/kernel.h>

#include <errno.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "motors.h"
#include "raster.h"
#include "motion_planner.h"
#include "serial_conn.h"      // top of motion_commands.c (for serial_conn_get_command / reply)



#define STX_BYTE 0x02                              // for the checksum

/* WHY the last command got ERR. sent to the app as "REASON <why>" right before the "ERR",
   so the app keeps its exact OK/ERR reply and can still log the reason. also goes to the debug UART */
static char why[48];

static void why_set(const char *fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(why, sizeof(why), fmt, ap);
    va_end(ap);
    printk("ERR %s\n", why);
}

/* the reset cause from boot, sent once as "BOOT <cause>" before the first reply
   (the app isn't connected yet when the board boots, so it can't go out then) */
static const char *boot_cause = NULL;

void commands_set_boot_cause(const char *cause) {
    boot_cause = cause;
}

static volatile bool    scan_requested = false;
static struct scan_job  requested_job;              // only written while scan_requested is false

static volatile bool home_requested = false;
static volatile bool reset_requested = false;

/* set by main every loop (commands_set_gates) */
static bool scan_ok     = false;    // SCAN may be accepted right now
static bool job_running = false;    // a scan job is running (scanning or resting between faces)
static bool in_error    = false;    // board is in ERROR (motors off): RESET is accepted

void commands_set_gates(bool ok, bool running, bool error) {
    scan_ok     = ok;
    job_running = running;
    in_error    = error;
}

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
        if (motion_planner_busy() || job_running) {
            why_set("BUSY");
            return -1;                      // don't home mid-move or mid-scan (incl. between faces) → ERR
        }
        home_requested = true;            // flag for main
        return 0;                           // → OK
    }



    /* RESET: get out of ERROR (after a limit switch / e-stop / fault) WITHOUT homing.
       main powers the drivers back up. that checks the e-stop is really released first:
       released -> "READY", still pressed -> "ERR ESTOP_PRESSED" (send RESET again after releasing) */
    if (strcmp(line, "RESET") == 0) {
        if (!in_error) {
            why_set("NOT_IN_ERROR");
            return -1;                      // nothing to reset → ERR
        }
        reset_requested = true;             // flag for main
        return 0;                           // → OK
    }

    if (strcmp(line, "PAUSE") == 0) {
        motion_planner_stop();              // stop any running move (motors stay powered)
        return 0;
    }

    if (strcmp(line, "CANCEL") == 0) {
        motion_planner_stop();
        scan_requested = false;      
        return 0;
    }


    if (strcmp(line, "RESUME") == 0) {
        // TODO: continue the scan, once the scan executor exists
        //check if the status of the motors (estop released/)
        // turn on the motor movement
    
        return 0;
    }

    why_set("UNKNOWN_CMD");
    return -1;
}

/* is this line a SCAN command? ("SCAN " + args) */
 bool is_scan_command(const char *line) {
        return strncmp(line, "SCAN ", 5) == 0;
    }
/* SCAN <threshold> <faces> <checksum>
   faces = one digit per face, scanned in that order, each face at most once:
     "SCAN 2 5 9"       one face  (face 5)
     "SCAN 0 12345 17"  all five faces, 1 then 2 ... then 5
   checksum = (STX + threshold + every face number) & 0xFF
   (for one face that's the same as the old single-face SCAN) */
int scan_command(const char *line) {
    int  threshold, checksum;
    char faces[MAX_SCAN_FACES + 2];         // +1 to catch "too many faces", +1 for '\0'

    if (sscanf(line, "SCAN %d %6s %d", &threshold, faces, &checksum) != 3) {
        why_set("BAD_SCAN_FORMAT");
        return -1;
    }

    struct scan_job job = { .count = 0, .threshold = threshold };
    int  face_sum = 0;
    bool seen[MAX_SCAN_FACES + 1] = { false };

    for (const char *c = faces; *c != '\0'; c++) {
        int face = *c - '0';
        if (*c < '0' || *c > '9' || face_get(face) == NULL) {
            why_set("BAD_FACE");       // not a digit, or not face 1-5
            return -1;
        }
        if (seen[face] || job.count >= MAX_SCAN_FACES) {
            why_set("BAD_FACE");       // same face twice / more than 5 faces
            return -1;
        }
        seen[face] = true;
        job.faces[job.count++] = face;
        face_sum += face;
    }

    if (((STX_BYTE + threshold + face_sum) & 0xFF) != checksum) {
        why_set("BAD_CHECKSUM");
        return -1;                          // → NAK
    }
    if (!scan_ok) {
        why_set("SCAN_NOT_ALLOWED");   // homing / error / powered down / already scanning
        return -1;
    }
    if (motion_planner_busy() || scan_requested) {
        why_set("BUSY");               // a JOG is still moving, or a scan is already waiting
        return -1;
    }

    requested_job  = job;
    scan_requested = true;                  // flag for main
    printk("OK SCAN (%d face%s)\n", job.count, job.count == 1 ? "" : "s");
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
        why_set("BAD_JOG_FORMAT");
        return -1;
    }

    if ((dir != 0 && dir != 1) || steps <= 0) {
        why_set("BAD_ARGS");
        return -1;
    }

    if (job_running) {
        why_set("SCAN_RUNNING");    // also between faces: a jog would throw off the next face
        return -1;
    }

    int axis = axis_from_letter(axis_letter);
    if (axis < 0) {
        why_set("BAD_AXIS");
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
        why_set("BUSY %c", axis_letter);               // already moving, send STOP or wait
        return -1;
    }
    if (ret == -EPERM) {
        why_set("NOT_POWERED %c", axis_letter);        // drivers off (after STOP / error / e-stop): send HOME
        return -1;
    }
    if (ret == -EACCES) {
        why_set("INTO_SWITCH %c", axis_letter);        // that axis is sitting on its switch: jog the other way
        return -1;
    }
    if (ret == -EDOM) {
        why_set("SOFT_LIMIT %c", axis_letter);         // homed, and the jog would leave the axis travel
        return -1;
    }
    if (ret != 0) {
        why_set("JOG_REJECTED %c %d", axis_letter, ret);
        return -1;
    }

    printk("OK JOG\n");                     // move STARTED (not finished)
    return 0;
}

bool scan_request_take(struct scan_job *job) {
    if (!scan_requested) {
        return false;
    }
    *job = requested_job;
    scan_requested = false;                 // clear it, so it only runs once
    return true;
}

bool reset_request_take(void) {
    if (!reset_requested) {
        return false;
    }
    reset_requested = false;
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

    if (boot_cause != NULL) {                    // first command since boot: say why we booted
        char line[64];
        snprintf(line, sizeof(line), "BOOT %s\n", boot_cause);
        serial_conn_reply(line);
        boot_cause = NULL;
    }

    why[0] = '\0';
    int result;
    if (is_jog_command(cmd)) {
        result = jog_command(cmd);
    } else if (is_scan_command(cmd)) {
        result = scan_command(cmd);
    } else {
        result = control_command(cmd);                    // STOP / HOME / RESET / PAUSE / CANCEL / RESUME
    }

    if (result != 0 && why[0] != '\0') {
        char line[64];
        snprintf(line, sizeof(line), "REASON %s\n", why);   // e.g. "REASON INTO_SWITCH Z"
        serial_conn_reply(line);
    }
    serial_conn_reply(result == 0 ? "OK\n" : "ERR\n");
}
