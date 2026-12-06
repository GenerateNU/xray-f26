#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>

#define BLINK_MS 500

static const struct gpio_dt_spec leds[] = {
    GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios),   // FW_STATUS_LED PC5
    GPIO_DT_SPEC_GET(DT_ALIAS(led1), gpios),   // LED_GREEN     PB10
    GPIO_DT_SPEC_GET(DT_ALIAS(led2), gpios),   // LED_RED       PE14
    GPIO_DT_SPEC_GET(DT_ALIAS(led3), gpios),   // LED_YELLOW    PE15
};



int main(void)
{
    for (size_t i = 0; i < ARRAY_SIZE(leds); i++) {
        if (!gpio_is_ready_dt(&leds[i])) {
            return 0;
        }
        gpio_pin_configure_dt(&leds[i], GPIO_OUTPUT_INACTIVE);
    }

    while (true) {
        for (size_t i = 0; i < ARRAY_SIZE(leds); i++) {
            gpio_pin_toggle_dt(&leds[i]);
        }
        k_msleep(BLINK_MS);
    }
    return 0;
}
