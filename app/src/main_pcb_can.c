#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/can.h>
#include <zephyr/sys/printk.h>

#define ESTOP_ID 0x101
#define COMMAND_ID 0x102
#define STATE_ID 0x103

#include "motor_pcb_can.h"

CAN_MSGQ_DEFINE(rx_msgq_main, 10);

K_MSGQ_DEFINE(rescan_q, 1, 20, 1);
K_MSGQ_DEFINE(pc_tx_q, 1, 20, 1);

bool RESCAN = false;

static const struct device *const can_dev = DEVICE_DT_GET(DT_CHOSEN(zephyr_canbus));

void can_rx_main(void *p1, void *p2, void *p3) {
    struct can_frame frame;

	while (1) {
		k_msgq_get(&rx_msgq_main, &frame, K_FOREVER);

        switch (frame.id) {
            case RAD_ID:
                if (RESCAN) {
                    k_msgq_put(&rescan_q, &frame.data[0], K_FOREVER);
                }

                k_msgq_put(&pc_tx_q, &frame.data[0], K_FOREVER);
                
                break;
            }
    }
}

int send_can_msg(int id, int data) {
    // can sending frame, it only sends 8 bits at a time, so data can't be longer than a byte.
    // I don't think the data is greater than 255, so it should be fine for now.
    struct can_frame frame = {
		.id = id,
		.flags = 0,
		.dlc = 1,
		.data = { data },
	};

	return can_send(can_dev, &frame, K_MSEC(100), NULL, NULL);
}

int main_pcb_can_init() {

    if (!device_is_ready(can_dev)) {
		return -1;
	}

    // accepts every message
    const struct can_filter can_filter_main = {
        .id = 0,
        .mask = 0,
        .flags = 0,
    };

    can_add_rx_filter_msgq(can_dev, &rx_msgq_main, &can_filter_main);

    if (can_start(can_dev) != 0) {
        return -1;
    };

    return 0;
}

K_THREAD_DEFINE(can_rx, 1024, can_rx_main, NULL, NULL, NULL, 5, 0, 0);

int main(void) {
    if (main_pcb_can_init() != 0) {
		printk("CAN setup failed");
	}

    while (true) {
        printk("starting");
        k_msleep(1000);
    }
}

//main
/*

K_THREAD_DEFINE(can_rx, 1024, can_rx_main, NULL, NULL, NULL, 5, 0, 0);

int main(void) {
    if (main_pcb_can_init() != 0) {
		printk("CAN setup failed");
	}

    while (true) {
        send_can_msg(COMMAND_ID, 2);
        k_msleep(1000);
    }
}
*/