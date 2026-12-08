#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include "rot_motors.h"
#include "rot_cmd.h"
#include "rot_armed.h"

/*
    MOTOR BOARD E-STOP: follows the Main Board's arm signal on ARMED_MOTOR (PA10).

    ARMED_MOTOR goes inactive (disarmed / e-stop):
        interrupt, straight away: pan + tilt ENABLE LOW, rot_estop = true
        -> any move in progress stops at the next step (ROT_MOVE_ESTOP)
        -> the state machine goes to ERROR and waits
    ARMED_MOTOR goes active again (re-armed: low -> high):
        rot_estop = false, and a HOME command goes into rot_cmd_q
    CAN ESTOP (motor_pcb_can.c) also sets rot_estop. It stays stopped until the
    next re-arm on the wire, even if the wire never went low.
        -> the state machine re-homes (positions can't be trusted after a hard stop)

    This pin is an INPUT here: the Main Board drives it. main.c must NOT drive PA10.
*/

/*
    1 = follow the ARMED_MOTOR wire (normal).
    0 = ignore it and always count as armed: ONLY for bench testing before the
        arm wire from the Main Board is connected (the CAN ESTOP message still works).
*/
#define ROT_USE_ARMED_PIN 1

#define USER_NODE DT_PATH(zephyr_user)
static const struct gpio_dt_spec armed_pin = GPIO_DT_SPEC_GET(USER_NODE, armed_motor_gpios); // PA10 in

static struct gpio_callback rot_armed_cb;
K_SEM_DEFINE(rot_armed_sem, 0, 1);

bool rot_armed(void)
{
    if (!ROT_USE_ARMED_PIN) {
        return true;
    }
    return gpio_pin_get_dt(&armed_pin) == 1;
}

/* runs the instant ARMED_MOTOR changes */
static void rot_armed_isr(const struct device *port, struct gpio_callback *cb, uint32_t pins)
{
    if (!rot_armed()) {
        rot_estop = true;                      // stops any move at the next step
        gpio_pin_set_dt(&r1_axis.ena, 0);      // tilt off
        gpio_pin_set_dt(&r2_axis.ena, 0);      // pan off
    }
    k_sem_give(&rot_armed_sem);                    // the thread handles re-arming + printing
}

static void rot_armed_thread(void *p1, void *p2, void *p3)
{
    if (!ROT_USE_ARMED_PIN) {
        return;
    }

    bool was_armed = rot_armed();
    bool reported = false;

    while (true) {
        k_sem_take(&rot_armed_sem, K_MSEC(50));    // wakes on a change, or every 50 ms
        bool armed = rot_armed();

        if (!armed && !rot_estop) {            // backup, in case the interrupt was missed
            rot_estop = true;
            gpio_pin_set_dt(&r1_axis.ena, 0);
            gpio_pin_set_dt(&r2_axis.ena, 0);
        }

        if (rot_estop && !reported) {
            printk("[PAN/TILT] E-STOP: pan + tilt OFF\n");
            reported = true;
        }

        /*
            only a RE-ARM (ARMED_MOTOR going low -> high) clears the e-stop.
            so a CAN ESTOP stays stopped even though the wire still says "armed",
            until the Main Board re-arms (its power_up() pulses MOTOR_ARM).
        */
        if (rot_estop && armed && !was_armed) {
            rot_estop = false;
            reported = false;
            printk("[PAN/TILT] re-armed: re-homing\n");
            struct rot_cmd home = { .type = ROT_CMD_HOME };
            k_msgq_put(&rot_cmd_q, &home, K_NO_WAIT);
        }

        was_armed = armed;
    }
}

K_THREAD_DEFINE(rot_armed_tid, 1024, rot_armed_thread, NULL, NULL, NULL, 2, 0, 0);

void rot_armed_init(void)
{
    if (!ROT_USE_ARMED_PIN) {
        printk("[PAN/TILT] ARMED_MOTOR pin ignored (ROT_USE_ARMED_PIN = 0)\n");
        rot_estop = false;
        return;
    }
    gpio_pin_configure_dt(&armed_pin, GPIO_INPUT);
    gpio_pin_interrupt_configure_dt(&armed_pin, GPIO_INT_EDGE_BOTH);   // pressed AND re-armed
    gpio_init_callback(&rot_armed_cb, rot_armed_isr, BIT(armed_pin.pin));
    gpio_add_callback(armed_pin.port, &rot_armed_cb);

    rot_estop = !rot_armed();                // start stopped if not armed yet
}
