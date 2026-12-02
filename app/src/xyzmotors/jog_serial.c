#include <zephyr/kernel.h>
#include <zephyr/drivers/uart.h>
#include "jog_commands.h"
#include "jog_serial.h"

/* adapted from Deven's pcb_pc_communication test */

#define STX 0x02
#define ETX 0x03

static const struct device *uart_pc = DEVICE_DT_GET(DT_NODELABEL(cdc_acm_uart0));

static char rx_line[32];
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
static void reply(const char *text) {
    while (*text) {
        uart_poll_out(uart_pc, *text);
        text++;
    }
}

int jog_serial_init(void) {
    if (!device_is_ready(uart_pc)) {
        return -1;
    }

    printf("jog_serial_init: uart_pc is ready\n");
    uart_irq_callback_user_data_set(uart_pc, pc_rx_isr, NULL);
    uart_irq_rx_enable(uart_pc);
    return 0;
}

void jog_serial_poll(void) {
    if (cmd_ready) {
        printf("jog_serial_poll: command ready: %s\n", rx_line);
        int result = motor_command(rx_line);
        reply(result == 0 ? "OK\n" : "ERR\n");
        cmd_ready = false;                     
    }
}