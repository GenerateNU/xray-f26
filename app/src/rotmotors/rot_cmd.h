#ifndef ROT_CMD_H
#define ROT_CMD_H

#include <zephyr/kernel.h>

/*
    commands for the pan/tilt state machine (rot_fsm.c).
    motor_pcb_can.c turns PAN_ID / TILT_ID / ESTOP CAN messages into these.
*/
enum rot_cmd_type {
    ROT_CMD_PAN_TO,           /* move pan to `angle` degrees */
    ROT_CMD_TILT_TO,          /* move tilt to `angle` degrees */
    ROT_CMD_GO_TO_FACE,       /* move both to a face from the face table (bench tests) */
    ROT_CMD_HOME,             /* find position 0 again */
    ROT_CMD_STOP,             /* park at 0 and turn the motors off */
};

struct rot_cmd {
    enum rot_cmd_type type;
    int angle;                /* degrees, for ROT_CMD_PAN_TO / ROT_CMD_TILT_TO */
    int face;                 /* for ROT_CMD_GO_TO_FACE */
};

extern struct k_msgq rot_cmd_q;          /* commands waiting (defined in rot_fsm.c) */
extern struct k_sem rot_task_done_sem;   /* given every time a command finishes */

int rot_num_faces(void);

#endif
