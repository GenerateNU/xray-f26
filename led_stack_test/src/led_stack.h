#ifndef LED_STACK_H
#define LED_STACK_H

/*
    LED stack (tower light) on the Main Board
        RED    = PB0
        YELLOW = PB1   (also used as "amber")
        GREEN  = PB2
*/
enum led_pattern {
    LED_OFF,              /* everything off */
    LED_HOMING,           /* solid yellow */
    LED_SCANNING,         /* green blinking */
    LED_RADIATION_HIGH,   /* red blinking */
    LED_TOO_CLOSE,        /* fast amber (yellow) blink */
    LED_ESTOP,            /* solid red */
    LED_SCAN_COMPLETE,    /* green: 3 quick flashes, pause, repeat */
};

/*
    show a pattern. Safe to call from anywhere, including an ISR (e.g. the e-stop).
    once LED_ESTOP is showing, only LED_HOMING or LED_OFF can replace it,
    so nothing can hide an e-stop by accident (it clears on the full reset / re-home).
*/
void led_stack_set(enum led_pattern pattern);

#endif
