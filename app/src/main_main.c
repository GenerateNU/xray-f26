#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/can.h>
#include <zephyr/sys/printk.h>

#include "main_to_app.h"
#include "main_pcb_can.h"

K_THREAD_DEFINE(sender, 1024, pc_mcu_communication_thread, NULL, NULL, NULL, 5, 0, 0);
K_THREAD_DEFINE(can_rx, 1024, can_rx_main, NULL, NULL, NULL, 5, 0, 0);
K_THREAD_DEFINE(pc_tx, 1024, pc_tx_thread, NULL, NULL, NULL, 5, 0, 0);

int main(void) {
    if (pc_serial_isr_init() != 0) {
        printk("PC UART setup failed\n");
        return 0;
    }

    if (main_pcb_can_init() != 0) {
		printk("CAN setup failed");
	}

    while (true) {
        printk("starting");
        k_msleep(1000);
    }
}
