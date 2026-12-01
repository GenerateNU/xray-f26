#ifndef JOG_COMMANDS_H
#define JOG_COMMANDS_H

#include <stdbool.h>        
#include "motors.h"         

#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/counter.h>



int motor_command(const char *line);


#endif