#include "jog_commands.h"
#include <zephyr/kernel.h>
// zephyr/device.h is included eventually through kernel.h
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/counter.h>

#include <stdio.h>      
#include <string.h>     

#include "motors.h"
//#include "stepgen.h"



static const struct axis *axis_from_letter(char c) {
    switch (c) {
        case 'X': return &x_axis;
        case 'Y': return &y_axis;
        case 'Z': return &z_axis;
        default:  return NULL;      // not a real axis
    }
}


int motor_command(const char *line) {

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
        //stepgen_stop();                    // stop any running move
        //safetytrigger
        return 0;
    }

    if (strcmp(line, "CANCEL") == 0) {
        //stepgen_stop();                    // stop the move
        // TODO: also clear the scan state, once the scan executor exists
        //safetytrigger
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

    const struct axis *axis = axis_from_letter(axis_letter);
    if (axis == NULL) {
        printk("ERR BAD_AXIS\n");
        return -1;
    }

    axis_move(axis, steps, dir, 1000);
    printk("OK JOG\n");
    return 0;
}



