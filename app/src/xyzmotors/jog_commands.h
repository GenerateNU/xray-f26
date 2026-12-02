#ifndef JOG_COMMANDS_H
#define JOG_COMMANDS_H

#include <stdbool.h>        
#include "motors.h"         

#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/counter.h>



int  motor_command(const char *line);    // STOP / PAUSE / CANCEL / SCAN / RESUME
bool is_jog_command(const char *line);  // true if line starts with "JOG "
int  jog_command(const char *line);     // JOG <axis> <dir> <steps>


#endif