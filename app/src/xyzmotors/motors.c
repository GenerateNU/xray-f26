// #include <stdio.h>
#include "motors.h"
#include <zephyr/kernel.h>
// zephyr/device.h is included eventually through kernel.h
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/spi.h>

#include "stepgen.h"
#include "motor_limit.h"    // estop_clear()

/*
    This is for the DM542T timing: 
    pulses must be >2.5 us 
    DIR needs to be set  >+ 5 us before stepping 
*/
#define X_STEP_PULSE_US 5
#define DIR_STEPUP_US 1000 // confirm after ehcking data sheet
#define MIN_STEP_INTERVAL_US 10 


// driver registers 
#define DRV_REG_CTRL2 0x05 //MICROSTEPPING BITS 0-3 + STEP/DIR pins we're leaving at 0
//#define DRV_REG_CTRL9 0x0c // EN_AUTO in bit 0 (AUTOMICROSTEPPING!!!)
//#define EN_OL_BIT 0x80 // bit 7 in CTRL9
#define DRV_READ_BIT (1u << 14) // bit 14 = 1 means read 

// EN_PUT
#define DRV_REG_CTRL1 0x04
#define CTRL1_DEFAULT   0x0F   /* TOFF=19us, DECAY=smart tune ripple control (datasheet defaults) */
#define EN_OUT_BIT      0x80  

#define MICROSTEP_1_4 0x04
#define FULL_STEP_71  0x01   // full step, coils at 71% (same torque as the microstep table; 0x00 = 100%, hotter)
#define STEP_MODE_REG (FULL_STEP ? FULL_STEP_71 : MICROSTEP_1_4)   // FULL_STEP lives in stepgen.h
#define EN_AUTO_BIT 0x01

/* 
Z AXIS 
#define DRV_REG_CTRL11   0x0E   // TRQ_DAC: the current dial (0-255)
#define DRV_REG_CTRL13   0x10   // VREF_INT_EN lives in bit 1
#define TRQ_DAC_VALUE    0xC9  
#define DRV_REG_CTRL10   0x0D   // ISTSL: holding current
#define ISTSL_VALUE      TRQ_DAC_VALUE   // same as moving current (for now)
#define CTRL13_VREF_INT  0x12   // internal 3.3V reference on (bit 1), rest at default


//TRQ_DAC_VALUE for Z: 0xC9

// TRQ_DAC_VALUE FOR X: 0xB4, 0x80, 0x20

*/
// VREF / current
#define DRV_REG_CTRL11   0x0E   // TRQ_DAC: the current dial (0-255)
#define DRV_REG_CTRL13   0x10   // VREF_INT_EN lives in bit 1
#define DRV_REG_CTRL10   0x0D   // ISTSL: holding current
#define CTRL13_VREF_INT  0x12   // internal 3.3V reference on (bit 1), rest at default

/* RUN CURRENT PER AXIS (TRQ_DAC, 0-255). more current = more torque at speed, but hotter.
   history: all axes 0xC9 -> 0x80 -> 0x60 (0a23bad). Z was originally tuned at 0xC9 and
   carries the sensor through a 30:1 gearbox: if Z stalls when going faster, raise Z first */
#define X_TRQ_DAC        0x60
#define Y_TRQ_DAC        0x48
#define Z_TRQ_DAC        0x60

/* IDLE POWER: X, Y and Z are all fully released when idle (release_when_idle + motors_rest).
   before Z is released (1 s after its last step), the driver's standstill current reduction
   drops it to Z_HOLD_VALUE (~70% of run) ~64 ms after the last step. values from TRQDAC.md */
#define DRV_REG_CTRL12   0x0F                          // EN_STSL lives in bit 7
#define CTRL12_STSL_ON   0xA0                          // EN_STSL = 1, rest at default (0x20)
#define Z_HOLD_VALUE     ((Z_TRQ_DAC * 7) / 10)        // Z holding current, ~70% of Z_TRQ_DAC


/*
    motor --> 200 full steps per rev x microstepping ( to match the uh dm542t dip switches)
*/
#define FULL_STEPS_PER_REV 200
// MICROSTEPS comes from stepgen.h (FULL_STEP switch)
#define STEPS_PER_REV (FULL_STEPS_PER_REV * MICROSTEPS)


/* 
    for SPI

   
*/
#define DRI_SPI_SET (SPI_OP_MODE_CONTROLLER | SPI_WORD_SET(16) | SPI_TRANSFER_MSB | SPI_MODE_CPHA)

/* 
GRAB DEM DEVICE TREE OVERLAY!!!! 
*/

#define USER_NODE DT_PATH(zephyr_user)

static const struct gpio_dt_spec motion_en = GPIO_DT_SPEC_GET(USER_NODE, motion_enable_gpios);
static const struct gpio_dt_spec motor_arm = GPIO_DT_SPEC_GET(USER_NODE, motor_arm_gpios);
static const struct gpio_dt_spec estop_status = GPIO_DT_SPEC_GET(USER_NODE, estop_pin_gpios);
static const struct gpio_dt_spec arm_status = GPIO_DT_SPEC_GET(USER_NODE, motor_arm_status_gpios);

/* true only after power_up() got all 3 drivers on. safe_trigger() clears it.
   anything that moves the motors checks this, so we never "move" with the drivers off. */
static volatile bool powered = false;

/* is each driver's ENA pin high right now? (see motors_wake / motors_rest) */
static bool outputs_on[3] = { false, false, false };

bool motors_powered(void) { return powered; }

/* +1 on every good power_up(). anything that depends on "nothing moved since X"
   (the homed zero, soft limits) remembers this number and is void once it changes */
static uint32_t power_id = 0;
uint32_t motors_power_id(void) { return power_id; }

/* ---- POWER-UP PACING: don't slam everything on at once ---- */
#define MOTOR_RAIL_SETTLE_MS   250   // after arming motor power: let the rail charge before waking drivers
#define AXIS_STAGGER_MS        200   // between enabling each driver: spreads out the inrush current


static int drv_write_reg(const struct axis *axis, uint8_t addy, uint8_t value) 
{
    // build the addy into bits 13-8, value into bits 7-0
    // rmbr:: bits 14 & 15 stay @ 0 for write
    // the << 8 is sliding it 8 slots left into bits 13-8, then drop the value into bottom 8 bits
    uint16_t tx = ((addy & 0x3F) << 8) | value;

    // wrap these presents 
    struct spi_buf buf = { .buf = &tx, .len = sizeof(tx) }; // single msg at &tx and how long it is
    struct spi_buf_set tx_set = { .buffers = &buf, .count = 1 }; // stack of msg, but just 1 msg

    // send the presents 
    return spi_write_dt(&axis->spi, &tx_set);
}
static int drv_read_reg(const struct axis *axis, uint8_t addy, uint8_t *value) {

    // we build. we read CTRL2. 
    uint16_t tx = DRV_READ_BIT | ((addy & 0x3F) << 8); // bit 14 = 1 means read, bits 13-8 = addy, bits 7-0 = 0
    uint16_t rx = 0; // where the presents will be received

    //wrap the presents, but now for 2. one for tx and one for rx 
    struct spi_buf tx_buf = { .buf = &tx, .len = sizeof(tx) };
    struct spi_buf rx_buf = { .buf = &rx, .len = sizeof(rx) };
    struct spi_buf_set tx_set = { .buffers = &tx_buf, .count = 1 };
    struct spi_buf_set rx_set = { .buffers = &rx_buf, .count = 1 };

    // spi_transsceive dt swaps notes. done? rx holds the driver's reply 
    int ret = spi_transceive_dt(&axis->spi, &tx_set, &rx_set);

    *value = rx & 0xFF; // grab the info inside of value of this addy
    return ret;
}

/* this axis's run current (X_/Y_/Z_TRQ_DAC) */
static uint8_t trq_dac(const struct axis *axis) {
    if (axis == &z_axis) return Z_TRQ_DAC;
    if (axis == &y_axis) return Y_TRQ_DAC;
    return X_TRQ_DAC;
}

static int drv_configure(const struct axis *axis) {

    // step mode: full step or 1/4 microstepping (FULL_STEP in stepgen.h)
    if (drv_write_reg(axis, DRV_REG_CTRL2, STEP_MODE_REG) != 0) {
        printk("ERROR! %s axis failed to set microstepping \n", axis->name);
        return -1;
    }


    drv_write_reg(axis, DRV_REG_CTRL11, trq_dac(axis));    // 1. set the current
    if (axis == &z_axis) {
        // Z: hold at ~70% when stopped (driver does the drop on its own)
        uint8_t value;
        drv_write_reg(axis, DRV_REG_CTRL10, Z_HOLD_VALUE);
        drv_write_reg(axis, DRV_REG_CTRL12, CTRL12_STSL_ON);
        drv_read_reg(axis, DRV_REG_CTRL12, &value);
        if (value != CTRL12_STSL_ON) {
            printk("WARNING! Z standstill reduction readback 0x%02X (want 0x%02X)\n",
                   value, CTRL12_STSL_ON);       // not fatal: Z just holds at full current
        }
    } else {
        drv_write_reg(axis, DRV_REG_CTRL10, trq_dac(axis)); // X/Y: unused (they get released instead)
    }
    drv_write_reg(axis, DRV_REG_CTRL13, CTRL13_VREF_INT);  // 2. turn on the internal reference

    printk("%s axis is configured \n", axis->name);
    return 0;
}


const struct axis x_axis = {
    .name = "X",
    .step   = GPIO_DT_SPEC_GET(DT_NODELABEL(driver_x), step_gpios),
    .dir    = GPIO_DT_SPEC_GET(DT_NODELABEL(driver_x), dir_gpios),
    .ena    = GPIO_DT_SPEC_GET(DT_NODELABEL(driver_x), ena_gpios),
    .limit  = GPIO_DT_SPEC_GET(DT_NODELABEL(driver_x), limit_gpios),
    .sleep  = GPIO_DT_SPEC_GET(DT_NODELABEL(driver_x), sleep_gpios),
    .nfault = GPIO_DT_SPEC_GET(DT_NODELABEL(driver_x), nfault_gpios),
    .spi    = SPI_DT_SPEC_GET(DT_NODELABEL(driver_x), DRI_SPI_SET),
};

const struct axis y_axis = {
    .name = "Y",
    .step = GPIO_DT_SPEC_GET(DT_NODELABEL(driver_y), step_gpios),
    .dir = GPIO_DT_SPEC_GET(DT_NODELABEL(driver_y), dir_gpios),
    .ena = GPIO_DT_SPEC_GET(DT_NODELABEL(driver_y), ena_gpios),
    .limit = GPIO_DT_SPEC_GET(DT_NODELABEL(driver_y), limit_gpios),
    .sleep = GPIO_DT_SPEC_GET(DT_NODELABEL(driver_y), sleep_gpios),
    .nfault = GPIO_DT_SPEC_GET(DT_NODELABEL(driver_y), nfault_gpios),
    .spi = SPI_DT_SPEC_GET(DT_NODELABEL(driver_y), DRI_SPI_SET),
};

const struct axis z_axis = {
    .name = "Z",
    .step = GPIO_DT_SPEC_GET(DT_NODELABEL(driver_z), step_gpios),
    .dir = GPIO_DT_SPEC_GET(DT_NODELABEL(driver_z), dir_gpios),
    .ena = GPIO_DT_SPEC_GET(DT_NODELABEL(driver_z), ena_gpios),
    .limit = GPIO_DT_SPEC_GET(DT_NODELABEL(driver_z), limit_gpios),
    .sleep = GPIO_DT_SPEC_GET(DT_NODELABEL(driver_z), sleep_gpios),
    .nfault = GPIO_DT_SPEC_GET(DT_NODELABEL(driver_z), nfault_gpios),
    .spi = SPI_DT_SPEC_GET(DT_NODELABEL(driver_z), DRI_SPI_SET),
};


void safe_trigger(void) {

    const struct axis *axes[] = { &x_axis, &y_axis, &z_axis };

    powered = false;                // from here on, nothing may move until power_up() again

    // 0. stop sending step pulses FIRST (kills the timer ISR)
    stepgen_stop();

    // 1. driver outputs off (instant, hardware)
    for (int i = 0; i < 3; i++) {
        gpio_pin_set_dt(&axes[i]->ena, 0);
        outputs_on[i] = false;
    }

    gpio_pin_set_dt(&motion_en, 0);
    gpio_pin_set_dt(&motor_arm, 0);

    // 3. EN_OUT off inside each driver 
    for (int i = 0; i < 3; i++) {
        drv_write_reg(axes[i], DRV_REG_CTRL1, CTRL1_DEFAULT);   // 0x0F = EN_OUT bit cleared
    }

    printk("SAFE STATE: all motors off\n");

}

// THIS IS OUR NEW LIKE PIN SETUP 

int axis_setup(const struct axis *axis) {
    
    if (!gpio_is_ready_dt(&axis->step) ||
        !gpio_is_ready_dt(&axis->dir) ||
        !gpio_is_ready_dt(&axis->ena) ||
        !gpio_is_ready_dt(&axis->limit) ||
        !gpio_is_ready_dt(&axis->sleep) ||
        !gpio_is_ready_dt(&axis->nfault)) {
            printk("ERROR! GPIO PORT IS NOT READY\n");
            return -1;
        }

    if (!spi_is_ready_dt(&axis->spi)) {
        printk("ERROR! SPI PORT IS NOT READY\n");
        return -1;
    }

    gpio_pin_configure_dt(&axis->step, GPIO_OUTPUT_INACTIVE);
    gpio_pin_configure_dt(&axis->dir, GPIO_OUTPUT_INACTIVE);
    gpio_pin_configure_dt(&axis->ena, GPIO_OUTPUT_INACTIVE);
    gpio_pin_configure_dt(&axis->sleep, GPIO_OUTPUT_INACTIVE);

    gpio_pin_configure_dt(&axis->nfault, GPIO_INPUT);
    gpio_pin_configure_dt(&axis->limit, GPIO_INPUT);

    printk("%s axis is ready \n", axis->name);

    return 0;

};


int motor_power(void) {
    if (!gpio_is_ready_dt(&motion_en) || !gpio_is_ready_dt(&motor_arm) ||
        !gpio_is_ready_dt(&estop_status) || !gpio_is_ready_dt(&arm_status)) {
        printk("ERROR! MOTOR POWER PINS NOT READY\n");
        return -1;
    }

    gpio_pin_configure_dt(&estop_status, GPIO_INPUT);
    gpio_pin_configure_dt(&arm_status, GPIO_INPUT);
    gpio_pin_configure_dt(&motion_en, GPIO_OUTPUT_INACTIVE);
    gpio_pin_configure_dt(&motor_arm, GPIO_OUTPUT_INACTIVE);   // starts LOW

    // 1. give permission
    gpio_pin_set_dt(&motion_en, 1);
    k_msleep(5);

    // 2. is the e-stop released? (HIGH = OK)
    if (gpio_pin_get_dt(&estop_status) != 1) {
        printk("ERROR! E-STOP pressed or not connected\n");
        safe_trigger();
        return POWER_ERR_ESTOP;
    }

    // 3. arm: LOW -> HIGH edge latches U6
    gpio_pin_set_dt(&motor_arm, 0);
    k_msleep(1);
    gpio_pin_set_dt(&motor_arm, 1);
    k_msleep(5);

    // 4. did it actually arm?
    if (gpio_pin_get_dt(&arm_status) != 1) {
        printk("ERROR! board did not arm\n");
        safe_trigger();
        return POWER_ERR_ARM;
    }

    printk("MOTORS ARMED\n");
    return 0;
}


int axis_enable(const struct axis *axis) {
    gpio_pin_set_dt(&axis->sleep, 1); //WAKE UPPP
    k_msleep(2);

    if (drv_configure(axis) != 0) {
        printk("ERROR! %s axis failed to configure \n", axis->name);
        safe_trigger();
        return -1;
    }

    // we're using an active low so 1 --> FAULT.
    if (gpio_pin_get_dt(&axis->nfault) == 1) { 
        printk("ERROR! %s axis has a fault \n", axis->name);
        safe_trigger();
        return -1;
    }


    // ENA pin stays LOW here: no coil current. only motors_wake() sets ENA high, right
    // before a move that uses this axis. (none of the checks below need current flowing)
    drv_write_reg(axis, 0x04, 0x8F);    //EN_OUT on (aka a switch inside the chip; ENA still gates it)

    uint8_t value;

    drv_read_reg(axis, DRV_REG_CTRL1, &value);
    if (value != (CTRL1_DEFAULT | EN_OUT_BIT)) {
        printk("ERROR! %s EN_OUT readback 0x%02X\n", axis->name, value);
        safe_trigger();
        return -1;
    }

    drv_read_reg(axis, DRV_REG_CTRL11, &value); // current setting
    if (value != trq_dac(axis)) {
        printk("ERROR! %s current readback 0x%02X\n", axis->name, value);
        safe_trigger();
        return -1;
    }

    drv_read_reg(axis, DRV_REG_CTRL13, &value); //is the internal ref on
    if (value != CTRL13_VREF_INT) {
        printk("ERROR! %s VREF readback 0x%02X\n", axis->name, value);
        safe_trigger();
        return -1;
    }

    drv_read_reg(axis, 0x00, &value);             // FAULT register
    if (value & 0x80) {
        printk("ERROR! %s fault register 0x%02X\n", axis->name, value);
        safe_trigger();
        return -1;
    }        // bit 7 = any fault

    
    printk("%s axis is configured + checked (coils off) \n", axis->name);
    return 0;
};


/* motor power + enable all 3 axes, one at a time with a pause in between.
   used at boot, after a critical error / STOP (REHOME), and to wake up after STOP MACHINE */
int power_up(void) {
    int r = motor_power();
    if (r != 0) {
        return r;                           // POWER_ERR_ESTOP / POWER_ERR_ARM
    }
    k_msleep(MOTOR_RAIL_SETTLE_MS);

    const struct axis *axes[] = { &x_axis, &y_axis, &z_axis };
    for (int i = 0; i < 3; i++) {
        if (axis_enable(axes[i]) != 0) {
            return POWER_ERR_DRIVER;        // axis_enable() already called safe_trigger()
        }
        // configured + fault-checked, but no coil current until a move needs this axis
        // (motors_wake turns it on). axis_enable never sets ENA high; this is just belt + braces
        gpio_pin_set_dt(&axes[i]->ena, 0);
        k_msleep(AXIS_STAGGER_MS);
    }

    // power-up takes ~1 s. was the e-stop hit (or did the latch drop) in that time?
    // (the e-stop ISR ignores presses while !powered, so check the pins directly here)
    if (!motors_hw_ok()) {
        printk("ERROR! e-stop / arm latch dropped during power-up\n");
        safe_trigger();
        return POWER_ERR_ESTOP;
    }

    estop_clear();                          // button checked released: forget older flags
                                            // (e.g. from our own safe_trigger dropping MOTION_EN)
    power_id++;                             // new power cycle: an old homed zero no longer counts
    powered = true;
    for (int i = 0; i < 3; i++) {
        outputs_on[i] = false;              // all coils off: each axis turns on when it moves
    }
    return 0;
}

/* LIVE hardware check (schematic: ESTOP_STATUS = PA7, ARMED_STATUS = PC4).
   ESTOP_STATUS high = e-stop released (and MOTION_EN on).
   ARMED_STATUS high = the U6 power latch is on.
   false = the motors have NO power in hardware, whatever the firmware thinks. */
bool motors_hw_ok(void) {
    return gpio_pin_get_dt(&estop_status) == 1 &&
           gpio_pin_get_dt(&arm_status) == 1;
}


/* ======================= IDLE RELEASE =======================
   drivers only drive the coils while moving (or just finished moving).
   idle = ENA low = no coil current: cooler motors + drivers, less power.
   the drivers stay configured and awake, and the step counter (position) is kept,
   so waking back up is just ENA high again.

   CAREFUL: with ENA low the motor can be turned by hand / pushed. if a carriage
   gets moved while released, the position is wrong until the next HOME.

   Z IS released too now. it carries the sensor, so this relies on the 30:1 gearbox
   not being back-driven: if Z sags / drops when released, set Z back to false
   (test: power on, let Z release, push down on Z: does it move?). */
static const bool release_when_idle[3] = { true, true, true };    // X, Y, Z

#define WAKE_SETTLE_MS  10      // after ENA high: let the coil current come up before stepping

/* turn on ONLY the axes in axis_mask (bit 0 = X, bit 1 = Y, bit 2 = Z) before a move.
   axes not in the mask are left as they are (off stays off) */
int motors_wake(uint8_t axis_mask) {
    if (!powered) {
        return -1;                          // power is off: needs power_up() (HOME), not a wake
    }

    const struct axis *axes[] = { &x_axis, &y_axis, &z_axis };
    uint8_t woke = 0;

    for (int i = 0; i < 3; i++) {
        if ((axis_mask & BIT(i)) && !outputs_on[i]) {
            gpio_pin_set_dt(&axes[i]->ena, 1);
            outputs_on[i] = true;
            woke |= BIT(i);
        }
    }
    if (!woke) {
        return 0;                           // already awake: no delay
    }

    k_msleep(WAKE_SETTLE_MS);

    // a driver that faults when its outputs come back on = critical
    for (int i = 0; i < 3; i++) {
        if ((woke & BIT(i)) && gpio_pin_get_dt(&axes[i]->nfault) == 1) {
            printk("ERROR! %s axis fault on wake\n", axes[i]->name);
            safe_trigger();
            return -1;
        }
    }
    return 0;
}

/* turn ONE axis off (ENA low), if it's allowed to be released (not Z) */
void motors_rest_axis(int axis_index) {
    const struct axis *axes[] = { &x_axis, &y_axis, &z_axis };

    if (axis_index < 0 || axis_index >= 3) {
        return;
    }
    if (release_when_idle[axis_index] && outputs_on[axis_index]) {
        gpio_pin_set_dt(&axes[axis_index]->ena, 0);
        outputs_on[axis_index] = false;
        printk("%s axis released (idle)\n", axes[axis_index]->name);
    }
}

/* turn off every axis that's allowed to be released */
void motors_rest(void) {
    for (int i = 0; i < 3; i++) {
        motors_rest_axis(i);
    }
}

//MOVE THE AXIS 

// which motor? (x,y,z?), 
// yo btw steps is j how many steps the motor takes (in microsteps) 

int axis_move (const struct axis *axis, int steps, int dir, uint32_t interval_us) {

    //spi_cs_control(&axis->spi, 1, 0); // set the CS pin to inactive (high) and 0 delay

    // make sure its not going too fast 
    if (interval_us < MIN_STEP_INTERVAL_US) {
        printk("ERROR: %s interval too small (%u us)\n", axis->name, interval_us);
        return 0; 
    };
    //set direction to whatever dir is @
    // we reach a specific motor's pin, direction
    gpio_pin_set_dt(&axis->dir, dir);
    k_busy_wait(DIR_STEPUP_US);

    // pulsing both high and low 
    for (int i = 0; i < steps; i ++) {
        gpio_pin_set_dt(&axis->step, 1);
        k_busy_wait(interval_us / 2);
        gpio_pin_set_dt(&axis->step, 0);
        k_busy_wait(interval_us - interval_us / 2);
    };

    return steps;
};


/* ======================= DIAGNOSTIC VERSION ======================= */
/* blink code: N blinks on the status LED = about to do step N.
   if the board reboots, count the blinks you saw last. */
static const struct gpio_dt_spec diag_led = GPIO_DT_SPEC_GET(USER_NODE, fwe_status_led_gpios);

static void diag_step(int n, const char *what)
{
    printk("[diag] step %d: %s\n", n, what);
    for (int i = 0; i < n; i++) {
        gpio_pin_set_dt(&diag_led, 1);
        k_msleep(150);
        gpio_pin_set_dt(&diag_led, 0);
        k_msleep(150);
    }
    k_msleep(1500);   /* gap so you can tell codes apart */
}

static void diag_dump_faults(const struct axis *axis)
{
    uint8_t f = 0, d1 = 0, d2 = 0;
    drv_read_reg(axis, 0x00, &f);   /* FAULT */
    drv_read_reg(axis, 0x01, &d1);  /* DIAG1: per-FET overcurrent */
    drv_read_reg(axis, 0x02, &d2);  /* DIAG2: UVLO / OTW / OTSD / stall / OL */
    printk("[diag]   %s FAULT=0x%02X DIAG1=0x%02X DIAG2=0x%02X nFAULT pin=%s\n",
           axis->name, f, d1, d2,
           gpio_pin_get_dt(&axis->nfault) ? "FAULT" : "ok");
}

int axis_enable_debug(const struct axis *axis)
{
    uint8_t value;

    diag_step(1, "nSLEEP high (wake driver)");
    gpio_pin_set_dt(&axis->sleep, 1);
    k_msleep(2);
    diag_dump_faults(axis);

    diag_step(2, "SPI config (microstep, TRQ_DAC, ISTSL, VREF)");
    if (drv_configure(axis) != 0) {
        printk("[diag] drv_configure failed\n");
        return -1;
    }
    diag_dump_faults(axis);

    diag_step(3, "ENA pin high");
    gpio_pin_set_dt(&axis->ena, 1);
    k_msleep(100);
    diag_dump_faults(axis);

    diag_step(4, "EN_OUT on (H-bridge drives coil current)");
    drv_write_reg(axis, DRV_REG_CTRL1, CTRL1_DEFAULT | EN_OUT_BIT);
    k_msleep(500);
    diag_dump_faults(axis);

    diag_step(5, "register readback");
    drv_read_reg(axis, DRV_REG_CTRL1, &value);
    printk("[diag]   CTRL1=0x%02X (want 0x%02X)\n", value, CTRL1_DEFAULT | EN_OUT_BIT);
    drv_read_reg(axis, DRV_REG_CTRL2, &value);
    printk("[diag]   CTRL2=0x%02X (want 0x%02X)\n", value, STEP_MODE_REG);
    drv_read_reg(axis, DRV_REG_CTRL11, &value);
    printk("[diag]   CTRL11=0x%02X (want 0x%02X)\n", value, trq_dac(axis));
    drv_read_reg(axis, DRV_REG_CTRL13, &value);
    printk("[diag]   CTRL13=0x%02X (want 0x%02X)\n", value, CTRL13_VREF_INT);

    printk("[diag] %s axis survived enable. holding 10s...\n", axis->name);
    for (int i = 0; i < 10; i++) {
        k_msleep(1000);
        diag_dump_faults(axis);
    }
    printk("[diag] done, no reset\n");
    return 0;
}


