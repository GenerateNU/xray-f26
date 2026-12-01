#ifndef DIAG_H
#define DIAG_H

#include "motors.h"

/* prints WHY the chip last reset (brown-out, watchdog, reset pin, etc) */
void diag_print_reset_cause(void);

/* same as axis_enable, but slowed down with a printk + LED blink code before
   every step. if the board resets, the last step printed / blinked is the culprit. */
int axis_enable_debug(const struct axis *axis);

#endif
