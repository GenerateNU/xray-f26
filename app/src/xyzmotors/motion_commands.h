#ifndef MOTION_COMMANDS_H
#define MOTION_COMMANDS_H

#include <stdbool.h>
#include <stdint.h>

/*
    MOTION COMMANDS: turns the raw text from the app into calls to the motion planner.
*/

int32_t mm_to_steps(int axis_index, float mm);
float steps_to_mm(int axis_index, int32_t steps);

int  control_command(const char *line); // STOP / PAUSE / CANCEL / SCAN / RESUME
bool is_jog_command(const char *line);  // true if line starts with "JOG "
int  jog_command(const char *line);     // JOG <axis> <dir> <steps>

#endif
