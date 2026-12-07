#ifndef main_pcb_can
#define main_pcb_can

extern struct k_msgq rescan_q;
extern struct k_msgq rad_q;

void can_rx_main(void *p1, void *p2, void *p3);
int main_pcb_can_init();

extern bool RESCAN;

#endif