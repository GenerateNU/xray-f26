#ifndef PCB_SERIAL_H
#define PCB_SERIAL_H

int add_pc_tx_msg(uint8_t data[], uint8_t len);
int pc_serial_isr_init();
void pc_mcu_communication_thread();
void pc_tx_thread(void *p1, void *p2, void *p3);

#endif