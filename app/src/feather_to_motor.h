#ifndef feather_to_motor
#define feather_to_motor

extern volatile uint8_t threshold;
int parse_packet(uint8_t frame[]);
int feather_serial_isr_init(void);
void buf_reader(void *p1, void *p2, void *p3);

#define STX 0x02
#define ETX 0x03

#endif