#ifndef JOG_SERIAL_H
#define JOG_SERIAL_H

#include <stdbool.h>        
#include "motors.h"         

#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/counter.h>



#include <stddef.h>

#define JOG_SERIAL_LINE_MAX 32

int  jog_serial_init(void);
bool jog_serial_get_command(char *out, size_t out_len);   // true = new command copied into out
void jog_serial_reply(const char *text);



#endif