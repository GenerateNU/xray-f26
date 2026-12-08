#ifndef ROT_ARMED_H
#define ROT_ARMED_H

#include <stdbool.h>

/* set up the ARMED_MOTOR pin (PA10) as an input + interrupt */
void rot_armed_init(void);

/* true when the Main Board says the motors are armed */
bool rot_armed(void);

#endif
