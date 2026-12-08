#ifndef MOTION_COMMANDS_H
#define MOTION_COMMANDS_H

#include <stdbool.h>

/*
    MOTION COMMANDS: turns the raw text from the app into calls to the motion planner.
*/

#define MAX_SCAN_FACES 5                             // faces 1-5, each at most once

// scan j*b
struct scan_job {
    int faces[MAX_SCAN_FACES];                       // in the order the app sent them
    int count;                                       // how many faces (1-5)
    int threshold;
};

int  control_command(const char *line);              // STOP / HOME / RESET / PAUSE / CANCEL / RESUME
bool is_jog_command(const char *line);               // true if line starts with "JOG "
int  jog_command(const char *line);                  // JOG <axis> <dir> <steps>
void jog_allow_wake(bool allow);                     // true = a JOG may power up after the idle power-down

bool is_scan_command(const char *line);              // true if line starts with "SCAN "
int  scan_command(const char *line);                 // SCAN <threshold> <faces> <checksum>
bool scan_request_take(struct scan_job *job);        // main asks: "was a scan requested?"
bool home_request_take(void);                        // main asks: "was a home requested?"
bool reset_request_take(void);                       // main asks: "was a RESET requested?" (only accepted in ERROR)

/* main tells the command parser what it may accept right now (call every loop):
   scan_ok:     a new SCAN may be accepted (only IDLE / TASK COMPLETED)
   job_running: a scan job is in progress, including the rest between faces.
                JOG and HOME get ERR, so nothing moves the gantry behind the scan's back */
void commands_set_gates(bool scan_ok, bool job_running, bool in_error);   // in_error: RESET accepted
void commands_set_boot_cause(const char *cause);   // sent once to the app as "BOOT <cause>"

void handle_app_command(void);                       // read + handle one command, reply OK/ERR

#endif
