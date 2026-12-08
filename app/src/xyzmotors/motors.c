// #include <stdio.h>
#include "motors.h"
#include <zephyr/kernel.h>
// zephyr/device.h is included eventually through kernel.h
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/spi.h>

//#include "stepgen.h"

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

//#define MICROSTEP_1_4 0x04
#define FULL_STEP     0x00   // MICROSTEP_MODE 0000b = full step, 100% current
#define EN_AUTO_BIT 0x01

/* 

//Z AXIS 
#define DRV_REG_CTRL11   0x0E   // TRQ_DAC: the current dial (0-255)
#define DRV_REG_CTRL13   0x10   // VREF_INT_EN lives in bit 1
#define TRQ_DAC_VALUE    0x70  
#define DRV_REG_CTRL10   0x0D   // ISTSL: holding current
#define ISTSL_VALUE      TRQ_DAC_VALUE   // same as moving current (for now)
#define CTRL13_VREF_INT  0x12   // internal 3.3V reference on (bit 1), rest at default

*/

//TRQ_DAC_VALUE for Z: 0xC9, 0x6B

// TRQ_DAC_VALUE FOR X: 0xB4, 0x80, 0x20


// VREF / current
#define DRV_REG_CTRL11   0x0E   // TRQ_DAC: the current dial (0-255)
#define DRV_REG_CTRL13   0x10   // VREF_INT_EN lives in bit 1
#define TRQ_DAC_VALUE    0x48   // boot current ~0.78 A (start of the ramp in main.c)
//#define TRQ_DAC_VALUE    0x35   // normal current ~2.11 A
//#define TRQ_DAC_VALUE    0x09   // SOFT START boot current: ~0.39 A (DDV: 10 A * (code+1)/256)
//#define TRQ_DAC_VALUE    0x97
#define DRV_REG_CTRL10   0x0D   // ISTSL: holding current
#define ISTSL_VALUE      TRQ_DAC_VALUE   // same as moving current (for now)
#define CTRL13_VREF_INT  0x12   // internal 3.3V reference on (bit 1), rest at default

/* ===== IDLE POWER (option C) =====
   X/Y: fully released (ENA low, 0 coil current) after IDLE_RELEASE_MS with no move.
        the next jog turns them back on. CAREFUL: released = can be pushed by hand.
   Z:   never released (carries the sensor, gravity). instead the driver's standstill
        current reduction drops it to Z_HOLD_VALUE (~70% of run) on its own
        ~64 ms after the last step (TSTSL_DLY default in CTRL13). values from TRQDAC.md */
#define IDLE_RELEASE_MS  1000                          // longer than the app's 300 ms hold-repeat gap
#define WAKE_SETTLE_MS   10                            // after turning an axis on: let the current build
#define DRV_REG_CTRL12   0x0F                          // EN_STSL lives in bit 7
#define CTRL12_STSL_ON   0xA0                          // EN_STSL = 1, rest at default (0x20)
#define Z_HOLD_VALUE     ((TRQ_DAC_VALUE * 7) / 10)    // Z holding current, ~70% of TRQ_DAC_VALUE
/*


*/
// SOFT START (commented out): boot at TRQ_DAC_VALUE, then main.c calls axis_torque_full()
//   ~1 s later to raise the moving current to TRQ_DAC_FULL
// #define TRQ_DAC_FULL     0x13   // ~0.78 A full-scale (DDV)


/*
    motor --> 200 full steps per rev x microstepping ( to match the uh dm542t dip switches)
*/
#define FULL_STEPS_PER_REV 200 
//#define MICROSTEPS 4
#define MICROSTEPS 1   // full step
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

static int drv_configure(const struct axis *axis) {

    uint8_t value;

    // set the stepping to full step
    // if (drv_write_reg(axis, DRV_REG_CTRL2, MICROSTEP_1_4) != 0) {   // 1/4 microstep
    if (drv_write_reg(axis, DRV_REG_CTRL2, FULL_STEP) != 0) {   // full step
        printk("ERROR! %s axis failed to set microstepping \n", axis->name);
        return -1;
    }


    drv_write_reg(axis, DRV_REG_CTRL11, TRQ_DAC_VALUE);    // 1. set the current
    // drv_write_reg(axis, DRV_REG_CTRL11, TRQ_DAC_START);    // SOFT START: 1. set the current (low for now)
    if (axis == &z_axis) {
        // Z: hold at ~70% when stopped (driver does the drop on its own)
        drv_write_reg(axis, DRV_REG_CTRL10, Z_HOLD_VALUE);
        drv_write_reg(axis, DRV_REG_CTRL12, CTRL12_STSL_ON);
        drv_read_reg(axis, DRV_REG_CTRL12, &value);
        if (value != CTRL12_STSL_ON) {
            printk("WARNING! Z standstill reduction readback 0x%02X (want 0x%02X)\n",
                   value, CTRL12_STSL_ON);       // not fatal: Z just holds at full current
        }
    } else {
        drv_write_reg(axis, DRV_REG_CTRL10, ISTSL_VALUE);  // X/Y: unused (they get released instead)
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

/* which axes are on right now, and when each one last moved (for the idle release) */
static bool    outputs_on[3]   = { false, false, false };          // X, Y, Z
static int64_t last_move_ms[3] = { 0, 0, 0 };
static const bool release_when_idle[3] = { true, true, false };    // Z stays on (gravity)

static int axis_index(const struct axis *axis) {
    if (axis == &x_axis) return 0;
    if (axis == &y_axis) return 1;
    return 2;
}

void safe_trigger(void) {

    const struct axis *axes[] = { &x_axis, &y_axis, &z_axis };

    // 1. driver outputs off (instant, hardware)
    for (int i = 0; i < 3; i++) {
        gpio_pin_set_dt(&axes[i]->ena, 0);
        outputs_on[i] = false;          // next jog has to enable it again (full checks)
    }

    gpio_pin_set_dt(&motion_en, 0);
    gpio_pin_set_dt(&motor_arm, 0);
    //stepgen_stop(); 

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
        return -1;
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
        return -1;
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


    gpio_pin_set_dt(&axis->ena, 1); // ENABLE MOTOR physcial wire from STM 32--ENable pin on driver
    drv_write_reg(axis, 0x04, 0x8F);    //EN_OUT on (aka a switch inside the chip)

    uint8_t value;

    drv_read_reg(axis, DRV_REG_CTRL1, &value);
    if (value != (CTRL1_DEFAULT | EN_OUT_BIT)) {
        printk("ERROR! %s EN_OUT readback 0x%02X\n", axis->name, value);
        safe_trigger();
        return -1;
    }

    drv_read_reg(axis, DRV_REG_CTRL11, &value); // current setting
    if (value != TRQ_DAC_VALUE) {
    // if (value != TRQ_DAC_START) {      // SOFT START: check for the low boot current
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

    
    printk("%s axis is enabled \n", axis->name);
    return 0;
};

/* turn an axis on ONLY when a move needs it. already on? nothing to do.
   off? full axis_enable() (config + fault/readback checks), then let the current build.
   returns -1 if it couldn't be enabled (axis_enable already called safe_trigger) */
int axis_wake(const struct axis *axis) {
    int i = axis_index(axis);

    if (outputs_on[i]) {
        return 0;
    }
    if (axis_enable(axis) != 0) {
        return -1;
    }
    outputs_on[i] = true;
    last_move_ms[i] = k_uptime_get();
    k_msleep(WAKE_SETTLE_MS);
    return 0;
}

/* call right after a move finishes: restarts that axis's idle timer */
void axis_mark_moved(const struct axis *axis) {
    last_move_ms[axis_index(axis)] = k_uptime_get();
}

/* call every main loop: X/Y that haven't moved for IDLE_RELEASE_MS get turned off.
   Z is never released here (it holds at Z_HOLD_VALUE instead) */
void motors_idle_tick(void) {
    const struct axis *axes[] = { &x_axis, &y_axis, &z_axis };
    int64_t now = k_uptime_get();

    for (int i = 0; i < 3; i++) {
        if (release_when_idle[i] && outputs_on[i] && now - last_move_ms[i] > IDLE_RELEASE_MS) {
            gpio_pin_set_dt(&axes[i]->ena, 0);                       // coil current off
            drv_write_reg(axes[i], DRV_REG_CTRL1, CTRL1_DEFAULT);    // EN_OUT off too
            outputs_on[i] = false;
            printk("%s axis released (idle)\n", axes[i]->name);
        }
    }
}

/* ===== SOFT START (commented out) =====
   bump the current from TRQ_DAC_VALUE up to TRQ_DAC_FULL
int axis_torque_full(const struct axis *axis) {
    uint8_t value;

    drv_write_reg(axis, DRV_REG_CTRL11, TRQ_DAC_FULL);
    drv_read_reg(axis, DRV_REG_CTRL11, &value);
    if (value != TRQ_DAC_FULL) {
        printk("ERROR! %s full current readback 0x%02X\n", axis->name, value);
        safe_trigger();
        return -1;
    }

    printk("%s axis current 0x%02X -> 0x%02X\n", axis->name, TRQ_DAC_VALUE, TRQ_DAC_FULL);
    return 0;
}
===== END SOFT START ===== */

/* set the moving current to any TRQ_DAC code (DDV: I = 10 A * (code+1)/256)
   and read it back. used by the current ramp in main.c */
int axis_set_torque(const struct axis *axis, uint8_t code) {
    uint8_t value;

    drv_write_reg(axis, DRV_REG_CTRL11, code);
    drv_read_reg(axis, DRV_REG_CTRL11, &value);
    if (value != code) {
        printk("ERROR! %s torque readback 0x%02X (want 0x%02X)\n", axis->name, value, code);
        safe_trigger();
        return -1;
    }

    printk("%s axis current 0x%02X (~%d mA)\n", axis->name, code, (10000 * (code + 1)) / 256);
    return 0;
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
    printk("[diag]   CTRL2=0x%02X (want 0x%02X)\n", value, FULL_STEP);
    drv_read_reg(axis, DRV_REG_CTRL11, &value);
    printk("[diag]   CTRL11=0x%02X (want 0x%02X)\n", value, TRQ_DAC_VALUE);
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

void axis_debug_step(const struct axis *axis)
{
    uint8_t before, after, fault, diag2;

    drv_read_reg(axis, 0x11, &before);      // INDEX1: CUR_A_POS
    axis_move(axis, 3, 1, 2000);            // 3 steps, slow, NOT a multiple of 16
    k_msleep(5);
    drv_read_reg(axis, 0x11, &after);
    drv_read_reg(axis, 0x00, &fault);
    drv_read_reg(axis, 0x02, &diag2);

    printk("[dbg] %s CUR_A_POS %u -> %u  FAULT=0x%02X DIAG2=0x%02X\n",
           axis->name, before, after, fault, diag2);
}