#ifndef SERIAL_CONN_H
#define SERIAL_CONN_H

#include <stdbool.h>     
#include <stdint.h>   
#include "motors.h"         

#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/counter.h>



#include <stddef.h>

#define SERIAL_CONN_LINE_MAX 32

int  serial_conn_init(void);
bool serial_conn_get_command(char *out, size_t out_len);   // true = new command copied into out
void serial_conn_reply(const char *text);



#endif