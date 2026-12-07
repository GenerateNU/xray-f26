// #include <stdio.h>
#include <zephyr/kernel.h>

#include "xyzmotors/motors.h"
#include "xyzmotors/motion_planner.h"
//#include "xyzmotors/stepgen.h"
#include "xyzmotors/jog_serial.h"
#include "xyzmotors/diag.h"

#include <stdio.h>

// zephyr/device.h is included eventually through kernel.h
#include <zephyr/drivers/gpio.h>

#include "main_to_app.h"
#include "main_pcb_can.h"


#define USER_NODE DT_PATH(zephyr_user)
static const struct gpio_dt_spec fw_status_pin = GPIO_DT_SPEC_GET(USER_NODE, fwe_status_led_gpios);

K_THREAD_DEFINE(sender, 1024, pc_mcu_communication_thread, NULL, NULL, NULL, 5, 0, 0);
K_THREAD_DEFINE(can_rx, 1024, can_rx_main, NULL, NULL, NULL, 5, 0, 0);
K_THREAD_DEFINE(pc_tx, 1024, pc_tx_thread, NULL, NULL, NULL, 5, 0, 0);

int main(void)
{
    //BLINK FW STATUS BIN FOR LIKE THREE TIMES ONCE ITS BOOTED!
    gpio_pin_configure_dt(&fw_status_pin, GPIO_OUTPUT_INACTIVE);
    for (int i = 0; i < 3; i++) {          // 3 quick blinks = "I just booted"
        gpio_pin_set_dt(&fw_status_pin, 1);
        k_msleep(100);
        gpio_pin_set_dt(&fw_status_pin, 0);
        k_msleep(100);
    }
    k_msleep(1000);

    /* ===== SOFT START (commented out) =====
    everything is configured and the y coils are on at the low current.
    open the app now. after TORQUE_DELAY_MS the loop below raises the
    current to TRQ_DAC_VALUE once.
    #define TORQUE_DELAY_MS 60000            // 60 s, change this to whatever
    int64_t torque_full_at = k_uptime_get() + TORQUE_DELAY_MS;
    bool torque_full = false;
    printk("configured. full current in %d s\n", TORQUE_DELAY_MS / 1000);
    ===== END SOFT START ===== 

    while (true) {
        /* ===== SOFT START (commented out) =====
        if (!torque_full && k_uptime_get() >= torque_full_at) {
            axis_torque_full(&y_axis);
            torque_full = true;
        }
        ===== END SOFT START ===== 

        jog_serial_poll();      // handle a command from the app, if one arrived
        k_msleep(10);
    }
    */


    //INIITALIZE THE MOTORS
    axis_setup(&x_axis);
    motor_power();


    k_msleep(500);
    axis_enable(&x_axis);

    //MOTOR MOVEMENT 
    axis_move(&x_axis, 1000, 1, 1000); // move 1000 steps in direction 1 with interval of 1000 us

    // initalize communication
    if (pc_serial_isr_init() != 0) {
        printk("PC UART setup failed\n");
        return 0;
    }

    if (main_pcb_can_init() != 0) {
		printk("CAN setup failed");
        return 0;
	}

    // JOGGGING THE MOTORS
    jog_serial_init();

    while (true) {
        printk("starting");
        jog_serial_poll();      // handle a command from the app, if one arrived
        k_msleep(10);
    }
}