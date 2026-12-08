#ifndef MOTOR_PCB_CAN_H
#define MOTOR_PCB_CAN_H

#include <stdint.h>

/*
    CAN message IDs, shared by both boards (the Main Board includes this file too).
    Angles are signed 16-bit degrees: data[0] = low byte, data[1] = high byte.
*/

/* Main Board -> Motor Board */
#define ESTOP_ID     0x101   // e-stop pressed: stop pan + tilt now
#define PAN_ID       0x203   // move pan to this angle   [angle low, angle high]
#define TILT_ID      0x204   // move tilt to this angle  [angle low, angle high]

/* Motor Board -> Main Board */
#define IMU_ID       0x201
#define DISTANCE_ID  0x202
#define RAD_ID       0x205
#define PAN_DONE_ID  0x206   // pan finished: where it ended up  [angle low, angle high]
#define TILT_DONE_ID 0x207   // tilt finished: where it ended up [angle low, angle high]

int motor_pcb_can_init(void);
int send_can_msg(int id, int data);          // 1 byte of data
int send_can_angle(int id, int16_t deg);     // 2 bytes: a signed angle in degrees

#endif