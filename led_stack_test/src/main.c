#include <zephyr/kernel.h>
#include "led_stack.h"

/*
    FAKE STATE MACHINE for testing the LED stack.

    Goes through a pretend scan on its own, holding each "state" for a few
    seconds and setting its light, the same way the real state machine will
    (one led_stack_set() call per state).

    When the real FSM is ready: delete this file, and put the same
    led_stack_set(...) calls in the real states. led_stack.c doesn't change.
*/

struct fake_state {
    const char *name;           // printed on the debug UART
    enum led_pattern led;       // what the LED stack should show
    int hold_ms;                // how long to stay in this state
};

/* one pretend scan, in order. Edit this list to try other orders or timings. */
static const struct fake_state script[] = {
    { "HOMING",                          LED_HOMING,         5000 },
    { "IDLE (waiting for the app)",      LED_OFF,            3000 },
    { "SCANNING",                        LED_SCANNING,       6000 },
    { "RADIATION TOO HIGH (rescanning)", LED_RADIATION_HIGH, 5000 },
    { "SCANNING",                        LED_SCANNING,       4000 },
    { "DISTANCE SENSOR TOO CLOSE",       LED_TOO_CLOSE,      5000 },
    { "SCANNING",                        LED_SCANNING,       4000 },
    { "SCAN COMPLETE",                   LED_SCAN_COMPLETE,  6000 },
    { "E-STOP PRESSED",                  LED_ESTOP,          5000 },
    // the list starts again with HOMING, which is what clears an e-stop
};
#define NUM_FAKE_STATES ((int)(sizeof(script) / sizeof(script[0])))

int main(void)
{
    printk("\n=== LED stack test: fake states ===\n");

    while (true) {
        for (int i = 0; i < NUM_FAKE_STATES; i++) {
            printk("STATE: %s\n", script[i].name);
            led_stack_set(script[i].led);
            k_msleep(script[i].hold_ms);
        }
    }

    return 0;
}
