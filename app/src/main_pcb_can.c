#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/can.h>
#include <zephyr/sys/printk.h>

#define ESTOP_ID 0x101
#define COMMAND_ID 0x102
#define STATE_ID 0x103

#include "motor_pcb_can.h"

CAN_MSGQ_DEFINE(rx_msgq_main, 10);

K_SEM_DEFINE(pan_done_sem, 0, 1);    // given when the Motor Board replies PAN_DONE
K_SEM_DEFINE(tilt_done_sem, 0, 1);   // given when the Motor Board replies TILT_DONE

K_MSGQ_DEFINE(rescan_q, 1, 20, 1);
K_MSGQ_DEFINE(rad_q, sizeof(uint8_t), 20, 1);

bool RESCAN = false;

static const struct device *const can_dev = DEVICE_DT_GET(DT_CHOSEN(zephyr_canbus));

void can_rx_main(void *p1, void *p2, void *p3) {
    struct can_frame frame;

	while (1) {
		k_msgq_get(&rx_msgq_main, &frame, K_FOREVER);
        printk("got data!");

        switch (frame.id) {
            case PAN_DONE_ID:
                k_sem_give(&pan_done_sem);
                break;
            case TILT_DONE_ID:
                k_sem_give(&tilt_done_sem);
                break;
            case RAD_ID:
                if (RESCAN) {
                    k_msgq_put(&rescan_q, &frame.data[0], K_FOREVER);
                }

                k_msgq_put(&rad_q, &frame.data[0], K_FOREVER);
                
                printk("recieved rad data!");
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

    printk("CAN MESSAGE SENT!");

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

/* ================= pan / tilt on the Motor Board (added) ================= */

#ifndef PAN_ID
#define PAN_ID  0x203
#endif
#ifndef TILT_ID
#define TILT_ID 0x204
#endif

/* 2 bytes: a signed angle in degrees (pan goes to 270, tilt goes negative) */
int send_can_angle(int id, int16_t deg)
{
    struct can_frame frame = {
        .id = id,
        .flags = 0,
        .dlc = 2,
        .data = { (uint8_t)(deg & 0xFF), (uint8_t)((deg >> 8) & 0xFF) },
    };

    return can_send(can_dev, &frame, K_MSEC(100), NULL, NULL);
}

/* 0 = no Motor Board connected yet: skip pan/tilt (so a scan doesn't wait 60 s for replies) */
#define PAN_TILT_ENABLED 1

/* tell the Motor Board to stop pan + tilt NOW (backup to the ARMED wire) */
void pan_tilt_estop(void)
{
    send_can_msg(ESTOP_ID, 1);
}

/* move tilt, then pan, and wait until both are done. 0 = ok, negative = no reply */
int move_pan_tilt(int16_t pan_deg, int16_t tilt_deg)
{
    if (!PAN_TILT_ENABLED) {
        return 0;
    }

    k_sem_reset(&tilt_done_sem);
    send_can_angle(TILT_ID, tilt_deg);
    if (k_sem_take(&tilt_done_sem, K_SECONDS(30)) != 0) {
        printk("no TILT_DONE from the Motor Board\n");
        return -1;
    }

    k_sem_reset(&pan_done_sem);
    send_can_angle(PAN_ID, pan_deg);
    if (k_sem_take(&pan_done_sem, K_SECONDS(30)) != 0) {
        printk("no PAN_DONE from the Motor Board\n");
        return -2;
    }
    return 0;
}

/* pan / tilt angles for each face: same numbers as raster.c: 1 TOP, 2 FRONT, 3 RIGHT, 4 BACK, 5 LEFT */
static const struct { int16_t pan, tilt; } face_angles[] = {
    {   0,  90 },
    {   0, -90 },
    {  90, -90 },
    { 180, -90 },
    { 270, -90 },
};

/* point the RadEye at a face. 0 = ok, negative = bad face / no reply */
int pan_tilt_for_face(int face)
{
    if (face < 1 || face > (int)(sizeof(face_angles) / sizeof(face_angles[0]))) {
        return -3;
    }
    return move_pan_tilt(face_angles[face - 1].pan, face_angles[face - 1].tilt);
}