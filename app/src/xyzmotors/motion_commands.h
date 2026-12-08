#ifndef MOTION_COMMANDS_H
#define MOTION_COMMANDS_H

#include <stdbool.h>

/*
    MOTION COMMANDS: turns the raw text from the app into calls to the motion planner.
*/

int  control_command(const char *line);              // STOP / PAUSE / CANCEL / RESUME
bool is_jog_command(const char *line);               // true if line starts with "JOG "
int  jog_command(const char *line);                  // JOG <axis> <dir> <steps>
void jog_allow_wake(bool allow);                     // true = a JOG may power up after the idle power-down

bool is_scan_command(const char *line);              // true if line starts with "SCAN "
int  scan_command(const char *line);                 // SCAN <threshold> <face> <checksum>
bool scan_request_take(int *face, int *threshold);   // main asks: "was a scan requested?"
bool home_request_take(void);                        // main asks: "was a home requested?"

void handle_app_command(void);                       // read + handle one command, reply OK/ERR

#endif