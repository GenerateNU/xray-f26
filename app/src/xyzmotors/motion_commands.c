#include "motion_commands.h"
#include <zephyr/kernel.h>

#include <errno.h>
#include <stdio.h>
#include <string.h>

#include "motors.h"
#include "motion_planner.h"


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
    if (strcmp(line, "STOP") == 0) { // string compare
        safe_trigger();
        printk("OK STOP\n");
        return 0;
    }
    /*

    if (strcmp(line, "HOME") == 0) {
        return home_all();                 // Z → X → Y (from homing.c)
    }

    */

    if (strcmp(line, "PAUSE") == 0) {
        motion_planner_stop();              // stop any running move (motors stay powered)
        return 0;
    }

    if (strcmp(line, "CANCEL") == 0) {
        motion_planner_stop();              // stop the move
        // TODO: also clear the scan state, once the scan executor exists
        return 0;
    }

    if (strcmp(line, "SCAN") == 0){
        //we need more commands/sepcificiations for this, but 
        // feed it into the motion planner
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
    if (ret == -EBUSY) {
        printk("ERR BUSY\n");               // already moving, send STOP or wait
        return -1;
    }
    if (ret != 0) {
        printk("ERR JOG_REJECTED (%d)\n", ret);
        return -1;
    }

    printk("OK JOG\n");                     // move STARTED (not finished)
    return 0;
}



