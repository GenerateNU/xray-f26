#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/sys/atomic.h>
#include "led_stack.h"

/*
    LED stack (tower light) on the Main Board.

    A small thread updates the lights every TICK_MS based on the current
    pattern, so the rest of the code just calls led_stack_set(...) once
    when the state changes. Nothing else has to keep blinking the LEDs.

        pattern              red      yellow        green
        LED_OFF              off      off           off
        LED_HOMING           off      ON            off
        LED_SCANNING         off      off           blink (slow)
        LED_RADIATION_HIGH   blink    off           off
        LED_TOO_CLOSE        off      blink (fast)  off
        LED_ESTOP            ON       off           off
        LED_SCAN_COMPLETE    off      off           3 quick flashes, pause
*/

#define TICK_MS              50     // how often the lights are updated
#define SLOW_BLINK_PERIOD_MS 1000   // scanning / radiation: 0.5 s on, 0.5 s off
#define FAST_BLINK_PERIOD_MS 200    // too close: 0.1 s on, 0.1 s off
#define FLASH_ON_MS          100    // scan complete: each flash is on this long
#define FLASH_GAP_MS         100    //                ...with this gap between flashes
#define FLASH_COUNT          3      //                ...this many flashes
#define FLASH_PAUSE_MS       1000   //                ...then this pause before repeating

/* pins come from app.overlay (zephyr,user) */
#define USER_NODE DT_PATH(zephyr_user)
static const struct gpio_dt_spec led_red    = GPIO_DT_SPEC_GET(USER_NODE, led_red_gpios);
static const struct gpio_dt_spec led_yellow = GPIO_DT_SPEC_GET(USER_NODE, led_yellow_gpios);
static const struct gpio_dt_spec led_green  = GPIO_DT_SPEC_GET(USER_NODE, led_green_gpios);

/* the pattern to show. atomic = safe to change from an ISR while the thread reads it */
static atomic_t current_pattern = ATOMIC_INIT(LED_OFF);

void led_stack_set(enum led_pattern pattern)
{
    // an e-stop can only be cleared by re-homing (or turning everything off)
    if (atomic_get(&current_pattern) == LED_ESTOP &&
        pattern != LED_HOMING && pattern != LED_OFF) {
        return;
    }
    atomic_set(&current_pattern, pattern);
}

/* ---------- helpers ---------- */

static void set_leds(bool red, bool yellow, bool green)
{
    gpio_pin_set_dt(&led_red, red);
    gpio_pin_set_dt(&led_yellow, yellow);
    gpio_pin_set_dt(&led_green, green);
}

/* on for the first half of each period, off for the second half */
static bool blink(uint32_t t_ms, uint32_t period_ms)
{
    return (t_ms % period_ms) < (period_ms / 2);
}

/* FLASH_COUNT quick flashes, then a pause, repeating */
static bool flashes(uint32_t t_ms)
{
    uint32_t one_flash = FLASH_ON_MS + FLASH_GAP_MS;
    uint32_t cycle = FLASH_COUNT * one_flash + FLASH_PAUSE_MS;
    uint32_t t = t_ms % cycle;

    if (t >= FLASH_COUNT * one_flash) {
        return false;                       // in the pause
    }
    return (t % one_flash) < FLASH_ON_MS;   // on part of a flash
}

/* ---------- the LED thread ---------- */

static void led_thread(void *p1, void *p2, void *p3)
{
    uint32_t t_ms = 0;                      // time since the pattern started
    enum led_pattern last = LED_OFF;

    if (!gpio_is_ready_dt(&led_red) || !gpio_is_ready_dt(&led_yellow) ||
        !gpio_is_ready_dt(&led_green)) {
        printk("ERROR! LED stack pins not ready\n");
        return;
    }
    gpio_pin_configure_dt(&led_red, GPIO_OUTPUT_INACTIVE);
    gpio_pin_configure_dt(&led_yellow, GPIO_OUTPUT_INACTIVE);
    gpio_pin_configure_dt(&led_green, GPIO_OUTPUT_INACTIVE);

    while (true) {
        enum led_pattern p = (enum led_pattern)atomic_get(&current_pattern);

        if (p != last) {                    // new pattern: start it from the beginning
            t_ms = 0;
            last = p;
        }

        switch (p) {
        case LED_OFF:            set_leds(false, false, false);                             break;
        case LED_HOMING:         set_leds(false, true, false);                              break;
        case LED_SCANNING:       set_leds(false, false, blink(t_ms, SLOW_BLINK_PERIOD_MS)); break;
        case LED_RADIATION_HIGH: set_leds(blink(t_ms, SLOW_BLINK_PERIOD_MS), false, false); break;
        case LED_TOO_CLOSE:      set_leds(false, blink(t_ms, FAST_BLINK_PERIOD_MS), false); break;
        case LED_ESTOP:          set_leds(true, false, false);                              break;
        case LED_SCAN_COMPLETE:  set_leds(false, false, flashes(t_ms));                     break;
        }

        k_msleep(TICK_MS);
        t_ms += TICK_MS;
    }
}

/* low priority (10): the lights never get in the way of the motors */
K_THREAD_DEFINE(led_tid, 512, led_thread, NULL, NULL, NULL, 10, 0, 0);
