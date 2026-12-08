#include <zephyr/kernel.h>
#include <zephyr/drivers/uart.h>
#include <string.h>
#include <stdint.h>
#include "motion_commands.h"
#include "serial_conn.h"

/* adapted from Deven's pcb_pc_communication test */

#define STX 0x02
#define ETX 0x03

/* which UART the app talks over:
   1 = ST-LINK VCP (LPUART1, PA2 TX / PA3 RX). the debug console is OFF in prj.conf,
       so printk text doesn't get mixed into the app's replies
   0 = PCB USB-C (CDC ACM). turn CONFIG_UART_CONSOLE back on in prj.conf too
   (no DTR wait either way: serial_conn_init never waited for the port to open) */
#define APP_OVER_STLINK_VCP  1

#if APP_OVER_STLINK_VCP
static const struct device *uart_pc = DEVICE_DT_GET(DT_NODELABEL(lpuart1));
#else
static const struct device *uart_pc = DEVICE_DT_GET(DT_NODELABEL(cdc_acm_uart0));
#endif

static char rx_line[SERIAL_CONN_LINE_MAX];
static int  rx_len = 0;
static volatile bool cmd_ready = false;

/* ISR: just collects letters. Never moves motors */
static void pc_rx_isr(const struct device *dev, void *user_data) {
    uint8_t byte;

    uart_irq_update(dev);
    while (uart_irq_rx_ready(dev)) {
        if (uart_fifo_read(dev, &byte, 1) <= 0) {
            break;
        }

        if (byte == STX) {
            rx_len = 0;                         
        } else if (byte == ETX) {
            rx_line[rx_len] = '\0';             
            cmd_ready = true;                 
        } else if (rx_len < sizeof(rx_line) - 1) {
            rx_line[rx_len] = byte;             
            rx_len += 1;                  
        }
    }
}

/* send text back to the app */
void serial_conn_reply(const char *text) {
    while (*text) {
        uart_poll_out(uart_pc, *text);
        text++;
    }
}

int serial_conn_init(void) {
    if (!device_is_ready(uart_pc)) {
        return -1;
    }
    uart_irq_callback_user_data_set(uart_pc, pc_rx_isr, NULL);
    uart_irq_rx_enable(uart_pc);
    return 0;
}

/* if a command arrived, copy it into out and return true.
   the copy + clear happens with interrupts locked, so the ISR can't
   overwrite rx_line halfway through, and a command that arrives while
   main is busy handling this one is NOT thrown away. */
bool serial_conn_get_command(char *out, size_t out_len) {
    bool got = false;

    unsigned int key = irq_lock();
    if (cmd_ready) {
        strncpy(out, rx_line, out_len - 1);
        out[out_len - 1] = '\0';
        cmd_ready = false;          // clear BEFORE we process, not after
        got = true;
    }
    irq_unlock(key);

    return got;
}