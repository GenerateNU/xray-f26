#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/can.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/sys/printk.h>

#include "motor_pcb_can.h"
#include "rotmotors/rot_cmd.h"      // pan/tilt commands -> rot_fsm.c
#include "rotmotors/rot_motors.h"   // r1_axis / r2_axis, rot_estop

#define IMU_ID 0x201
#define DISTANCE_ID 0x202
#define PAN_ID 0x203
#define TILT_ID 0x204
#define RAD_ID 0x205

CAN_MSGQ_DEFINE(rx_msgq_motor, 10);

static const struct device *const can_dev = DEVICE_DT_GET(DT_CHOSEN(zephyr_canbus));

/* a signed angle in degrees from bytes 0 (low) and 1 (high) */
static int16_t frame_angle(const struct can_frame *frame) {
    return (int16_t)(frame->data[0] | (frame->data[1] << 8));
}

void can_rx_motor(void *p1, void *p2, void *p3) {
    struct can_frame frame;

	while (1) {
		k_msgq_get(&rx_msgq_motor, &frame, K_FOREVER);

        switch (frame.id) {
            case ESTOP_ID:
                // stop pan + tilt straight away (backup to the ARMED_MOTOR wire)
                rot_estop = true;
                gpio_pin_set_dt(&r1_axis.ena, 0);
                gpio_pin_set_dt(&r2_axis.ena, 0);
                printk("CAN: ESTOP, pan + tilt OFF\n");
                break;

            case PAN_ID:
            case TILT_ID: {
                // move pan / tilt to this angle: rot_fsm.c does the move,
                // then replies PAN_DONE_ID / TILT_DONE_ID with where it ended up
                if (frame.dlc < 2) {
                    break;
                }
                struct rot_cmd cmd = {
                    .type = (frame.id == PAN_ID) ? ROT_CMD_PAN_TO : ROT_CMD_TILT_TO,
                    .angle = frame_angle(&frame),
                };
                k_msgq_put(&rot_cmd_q, &cmd, K_NO_WAIT);
                break;
            }
        }
    }
}


/* (added for pan/tilt) nothing else starts the CAN receive thread, so it starts here */
K_THREAD_DEFINE(can_rx_motor_tid, 1024, can_rx_motor, NULL, NULL, NULL, 5, 0, 0);

static void tx_done(const struct device *dev, int error, void *user_data)
{
    if (error != 0) {
        printk("tx error %d\n", error);
    }
}

int send_can_msg(int id, int data) {
    printk("sending");

    struct can_frame frame = {
        .id = id,
        .flags = 0,
        .dlc = 1,
        .data = { data },
    };

    return can_send(can_dev, &frame, K_MSEC(100), tx_done, NULL);
}

/* 2 bytes: a signed angle in degrees (pan goes to 270, tilt goes negative) */
int send_can_angle(int id, int16_t deg) {
    struct can_frame frame = {
        .id = id,
        .flags = 0,
        .dlc = 2,
        .data = { (uint8_t)(deg & 0xFF), (uint8_t)((deg >> 8) & 0xFF) },
    };

    return can_send(can_dev, &frame, K_MSEC(100), tx_done, NULL);
}

int motor_pcb_can_init() {
    if (!device_is_ready(can_dev)) {
		return -1;
	}

    const struct can_filter can_filter_main = {
        .id = 0,
        .mask = 0,
        .flags = 0,
    };

    can_add_rx_filter_msgq(can_dev, &rx_msgq_motor, &can_filter_main);

    if (can_start(can_dev) != 0) {
        return -1;
    };

    return 0;
}

/*
int main(void) {
    if (motor_pcb_can_init() != 0) {
		printk("CAN setup failed");
	}

    while (true) {
        printk("line 66");
        send_can_msg(IMU_ID, 2);
        k_msleep(1000);
    }
}
*/
