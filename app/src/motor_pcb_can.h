#ifndef motor_pcb_can
#define motor_pcb_can

#define IMU_ID 0x201
#define DISTANCE_ID 0x202
#define PAN_ID  0x203
#define TILT_ID 0x204
#define RAD_ID 0x205

int send_can_msg(int id, int data);

int motor_pcb_can_init();

#endif