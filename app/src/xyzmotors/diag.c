#include <zephyr/kernel.h>
#include <zephyr/drivers/hwinfo.h>
#include "diag.h"

#include <string.h>

/* short names for the app ("BOOT BROWNOUT PIN"). careful: on the STM32G4 a normal
   power-on ALSO sets the brown-out flag (there's no separate power-on flag),
   so BROWNOUT right after you plug in is normal. BROWNOUT while it was already
   running (you didn't touch the power) = the 3.3 V really sagged */
static char cause_text[64];

static void cause_add(const char *name) {
    if (cause_text[0] != '\0') {
        strncat(cause_text, " ", sizeof(cause_text) - strlen(cause_text) - 1);
    }
    strncat(cause_text, name, sizeof(cause_text) - strlen(cause_text) - 1);
}

const char *diag_print_reset_cause(void)
{
    uint32_t cause = 0;

    cause_text[0] = '\0';
    if (hwinfo_get_reset_cause(&cause) != 0) {
        printk("[diag] could not read reset cause\n");
        return "UNKNOWN";
    }

    printk("[diag] reset cause = 0x%08x:", cause);
    if (cause & RESET_POR)            printk(" POWER-ON");
    if (cause & RESET_BROWNOUT)       printk(" BROWNOUT (3.3V sagged!)");
    if (cause & RESET_PIN)            printk(" NRST-PIN");
    if (cause & RESET_WATCHDOG)       printk(" WATCHDOG");
    if (cause & RESET_SOFTWARE)       printk(" SOFTWARE");
    if (cause & RESET_LOW_POWER_WAKE) printk(" LOW-POWER");
    if (cause & RESET_CPU_LOCKUP)     printk(" CPU-LOCKUP (crash)");
    printk("\n");

    if (cause & RESET_POR)            cause_add("POWER_ON");
    if (cause & RESET_BROWNOUT)       cause_add("BROWNOUT");
    if (cause & RESET_PIN)            cause_add("PIN");
    if (cause & RESET_WATCHDOG)       cause_add("WATCHDOG");
    if (cause & RESET_SOFTWARE)       cause_add("SOFTWARE");
    if (cause & RESET_LOW_POWER_WAKE) cause_add("LOW_POWER");
    if (cause & RESET_CPU_LOCKUP)     cause_add("CPU_LOCKUP");
    if (cause_text[0] == '\0')        cause_add("NONE");

    /* clear the flags so the next boot shows only the NEW reason */
    hwinfo_clear_reset_cause();
    return cause_text;
}
