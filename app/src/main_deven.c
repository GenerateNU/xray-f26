/* Deven's older Feather -> motor board -> CAN test (was app/src/main.c on pcb_pc_communication).
   MOTOR BOARD program. build: west build -p -b motorboard app -- -DTEST_APP=deven */
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/can.h>
#include <zephyr/sys/printk.h>

#include "feather_to_motor.h"
#include "motor_pcb_can.h"

K_THREAD_DEFINE(reader, 1024, buf_reader, NULL, NULL, NULL, 5, 0, 0);

int main(void) {
    printk("STARTED");
    
    if (motor_pcb_can_init() != 0) {
        printk("CAN setup failed\n");
        return 0;
    }

    if (feather_serial_isr_init() != 0) {
        printk("UART setup failed\n");
        return 0;
    }

    while (true) {
        printk("Starting");
        k_msleep(2000);
    }
}
