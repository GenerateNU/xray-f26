#ifndef main_pcb_can
#define main_pcb_can

extern struct k_msgq rescan_q;
extern struct k_msgq rad_q;

void can_rx_main(void *p1, void *p2, void *p3);
int main_pcb_can_init();

extern bool RESCAN;

/* --- pan / tilt on the Motor Board --- */
#include <stdint.h>
int move_pan_tilt(int16_t pan_deg, int16_t tilt_deg);
int pan_tilt_for_face(int face);
void pan_tilt_estop(void);
#endif