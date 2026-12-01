#ifndef JOG_SERIAL_H
#define JOG_SERIAL_H

#include <stdbool.h>        
#include "motors.h"         

#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/counter.h>



int jog_serial_init(void);
void jog_serial_poll(void);



#endif