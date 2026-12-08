#include <zephyr/kernel.h>
#include <zephyr/drivers/hwinfo.h>
#include "diag.h"

void diag_print_reset_cause(void)
{
    uint32_t cause = 0;

    if (hwinfo_get_reset_cause(&cause) != 0) {
        printk("[diag] could not read reset cause\n");
        return;
    }

    printk("[diag] reset cause = 0x%08x:", cause);
    if (cause & RESET_POR)            printk(" POWER-ON");
    if (cause & RESET_BROWNOUT)       printk(" BROWNOUT (3.3V sagged!)");
    if (cause & RESET_PIN)            printk(" NRST-PIN");
    if (cause & RESET_WATCHDOG)       printk(" WATCHDOG");
    if (cause & RESET_SOFTWARE)       printk(" SOFTWARE");
    if (cause & RESET_LOW_POWER_WAKE) printk(" LOW-POWER");
    printk("\n");

    /* clear the flags so the next boot shows only the NEW reason */
    hwinfo_clear_reset_cause();
}
