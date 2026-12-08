/*
 * rot_motors.c - the two rotational motors (R1 = tilt, R2 = pan) on the Motor Board
 *
 *   - SPI is only used at startup, to set up each driver chip (stepping mode,
 *     current, outputs on). It replaces the DIP switches on the DM542T.
 *   - Moving is STEP / DIR pins, with a speed ramp at both ends of every move.
 *
 * EACH motor has its own settings (the ones that worked in testing):
 *   TILT (R1): 1/2 step     | current 0x3B (~1170 mA peak) | 15 RPM | direction flipped
 *   PAN  (R2): full step 71% | current 0x3B                | 15 RPM
 * Change them in the "per-motor settings" section below.
 */

#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/spi.h>
#include <math.h>
#include "rot_motors.h"

volatile bool rot_estop = false;   // set by armed.c / the CAN ESTOP message

/* ================= per-motor settings ================= */

/* TILT (R1) */
#define R1_TRQ_DAC      0x3B    // ~1170 mA peak on DDW (worked in the sweep)
#define R1_STEP_MODE    0x03    // 1/2 step
#define R1_MICROSTEPS   2       // must match R1_STEP_MODE (1/2 step = 2)
#define R1_FULLSTEP_US  20000   // 15 RPM
#define R1_INVERT       true    // direction that's right
#define R1_HOME_DIR     -1      // which way to creep to find its switch

/* PAN (R2) */
#define R2_TRQ_DAC      0x3B    // ~1170 mA full scale, 71% in this mode
#define R2_STEP_MODE    0x01    // full step, 71% current
#define R2_MICROSTEPS   1       // must match R2_STEP_MODE (full step = 1)
#define R2_FULLSTEP_US  20000   // 15 RPM
#define R2_INVERT       false
#define R2_HOME_DIR     -1

/*
    stepping modes (DRV8462 CTRL2):  0x01 = full step 71%   0x00 = full step 100% (hotter)
                                     0x03 = 1/2 step        0x04 = 1/4 step
    current (DDW board): peak mA = 5000 x (TRQ_DAC + 1) / 256   e.g. 0x3B = ~1170 mA
    speed: microseconds per FULL step. 40000 = 7.5 RPM, 20000 = 15 RPM, 10000 = 30 RPM
*/

/* ================= shared stepping settings ================= */

#define FULL_STEPS_PER_REV  200
#define GEAR_RATIO          1.0     // motor turns per output turn (1.0 = direct drive)
#define DIR_SETUP_US        1000    // DIR settles before the first step
#define STEP_PULSE_US       10      // short, clean STEP pulse
#define RAMP_FULLSTEPS      15      // ramp length at each end of a move, in full steps
#define MIN_FULLSTEP_US     4000    // max speed cap: 75 RPM
#define SETTLE_MS           300     // let the motor stop shaking after a move

/* homing (only used when ROT_USE_LIMIT_SWITCHES = 1) */
#define HOME_MAX_DEG        360.0   // give up if no switch within this far
#define HOME_BACKOFF_DEG    5.0     // after the switch, back off this far = position 0

/* ================= driver chip (DRV8462) registers ================= */

#define DRV_REG_FAULT    0x00   // FAULT register, bit 7 = any fault
#define DRV_REG_CTRL1    0x04   // EN_OUT lives in bit 7
#define DRV_REG_CTRL2    0x05   // stepping mode in bits 0-3
#define DRV_REG_CTRL9    0x0C   // EN_AUTO (auto microstepping) in bit 0
#define DRV_REG_CTRL10   0x0D   // ISTSL: holding current
#define DRV_REG_CTRL11   0x0E   // TRQ_DAC: the current dial (0-255)
#define DRV_REG_CTRL12   0x0F   // EN_STSL (bit 7) + TSTSL_FALL (bits 6-3): standstill power saving
#define DRV_REG_CTRL13   0x10   // TSTSL_DLY (bits 7-2) + VREF_INT_EN (bit 1)
#define DRV_READ_BIT     (1u << 14)   // bit 14 = 1 means read

#define CTRL1_DEFAULT    0x0F   // TOFF / DECAY datasheet defaults
#define EN_OUT_BIT       0x80   // turns the motor outputs on inside the chip
#define EN_AUTO_OFF      0x00   // auto microstepping off
#define CTRL13_VREF_INT  0x12   // internal 3.3V reference on (bit 1)
#define CTRL12_STSL      0x00   // standstill power saving OFF: full holding current
#define FAULT_ANY_BIT    0x80

/* SPI settings: 16-bit messages, most significant bit first, mode 1 (same as X/Y/Z) */
#define DRI_SPI_SET (SPI_OP_MODE_MASTER | SPI_WORD_SET(16) | SPI_TRANSFER_MSB | SPI_MODE_CPHA)

#define USER_NODE DT_PATH(zephyr_user)   // pins come from app.overlay


/* ---------- talking to the driver over SPI ---------- */

static int drv_write_reg(const struct rot_axis *axis, uint8_t addy, uint8_t value)
{
    // bits 13-8 = register address, bits 7-0 = the value. bits 14 & 15 stay 0 = write
    uint16_t tx = ((addy & 0x3F) << 8) | value;

    struct spi_buf buf = { .buf = &tx, .len = sizeof(tx) };
    struct spi_buf_set tx_set = { .buffers = &buf, .count = 1 };

    return spi_write_dt(&axis->spi, &tx_set);
}

static int drv_read_reg(const struct rot_axis *axis, uint8_t addy, uint8_t *value)
{
    // bit 14 = 1 means read, bits 13-8 = address, bits 7-0 = 0
    uint16_t tx = DRV_READ_BIT | ((addy & 0x3F) << 8);
    uint16_t rx = 0;

    struct spi_buf tx_buf = { .buf = &tx, .len = sizeof(tx) };
    struct spi_buf rx_buf = { .buf = &rx, .len = sizeof(rx) };
    struct spi_buf_set tx_set = { .buffers = &tx_buf, .count = 1 };
    struct spi_buf_set rx_set = { .buffers = &rx_buf, .count = 1 };

    int ret = spi_transceive_dt(&axis->spi, &tx_set, &rx_set);

    *value = rx & 0xFF;   // the register's value is in the bottom 8 bits
    return ret;
}

/* the "DIP switches", but set over SPI, using THIS motor's own settings */
static int drv_configure(const struct rot_axis *axis)
{
    uint8_t value;

    if (drv_write_reg(axis, DRV_REG_CTRL2, axis->step_mode) != 0) {      // stepping mode
        printk("ERROR! %s failed to set stepping mode \n", axis->name);
        return -1;
    }
    if (drv_write_reg(axis, DRV_REG_CTRL9, EN_AUTO_OFF) != 0) {          // auto microstepping off
        printk("ERROR! %s failed to set CTRL9 \n", axis->name);
        return -1;
    }

    drv_write_reg(axis, DRV_REG_CTRL11, axis->trq_dac);   // moving current
    drv_write_reg(axis, DRV_REG_CTRL10, axis->trq_dac);   // holding current = the same
    drv_write_reg(axis, DRV_REG_CTRL13, CTRL13_VREF_INT); // internal reference
    drv_write_reg(axis, DRV_REG_CTRL12, CTRL12_STSL);     // standstill power saving OFF

    // read the current back AFTER writing it: if it matches, SPI to this driver works
    drv_read_reg(axis, DRV_REG_CTRL11, &value);
    if (value != axis->trq_dac) {
        printk("ERROR! %s current readback 0x%02X (SPI not working?) \n", axis->name, value);
        return -1;
    }

    printk("%s is configured (mode 0x%02X, current 0x%02X) \n",
           axis->name, axis->step_mode, axis->trq_dac);
    return 0;
}


/* ---------- the two motors (pins + SPI from app.overlay, settings from above) ---------- */

const struct rot_axis r1_axis = {
    .name = "R1 (tilt)",
    .step = GPIO_DT_SPEC_GET(USER_NODE, r1_step_gpios),
    .dir = GPIO_DT_SPEC_GET(USER_NODE, r1_dir_gpios),
    .ena = GPIO_DT_SPEC_GET(USER_NODE, r1_ena_gpios),
    .sleep = GPIO_DT_SPEC_GET(USER_NODE, r1_sleep_gpios),
    .nfault = GPIO_DT_SPEC_GET(USER_NODE, r1_nfault_gpios),
    .limit = GPIO_DT_SPEC_GET(USER_NODE, r1_limit_gpios),
    .spi = SPI_DT_SPEC_GET(DT_NODELABEL(driver_r1), DRI_SPI_SET),
    .trq_dac = R1_TRQ_DAC,
    .step_mode = R1_STEP_MODE,
    .microsteps = R1_MICROSTEPS,
    .fullstep_us = R1_FULLSTEP_US,
    .invert = R1_INVERT,
    .home_dir = R1_HOME_DIR,
};

const struct rot_axis r2_axis = {
    .name = "R2 (pan)",
    .step = GPIO_DT_SPEC_GET(USER_NODE, r2_step_gpios),
    .dir = GPIO_DT_SPEC_GET(USER_NODE, r2_dir_gpios),
    .ena = GPIO_DT_SPEC_GET(USER_NODE, r2_ena_gpios),
    .sleep = GPIO_DT_SPEC_GET(USER_NODE, r2_sleep_gpios),
    .nfault = GPIO_DT_SPEC_GET(USER_NODE, r2_nfault_gpios),
    .limit = GPIO_DT_SPEC_GET(USER_NODE, r2_limit_gpios),
    .spi = SPI_DT_SPEC_GET(DT_NODELABEL(driver_r2), DRI_SPI_SET),
    .trq_dac = R2_TRQ_DAC,
    .step_mode = R2_STEP_MODE,
    .microsteps = R2_MICROSTEPS,
    .fullstep_us = R2_FULLSTEP_US,
    .invert = R2_INVERT,
    .home_dir = R2_HOME_DIR,
};


/* ---------- pin setup ---------- */

int rot_axis_setup(const struct rot_axis *axis)
{
    if (!gpio_is_ready_dt(&axis->step) ||
        !gpio_is_ready_dt(&axis->dir) ||
        !gpio_is_ready_dt(&axis->ena) ||
        !gpio_is_ready_dt(&axis->sleep) ||
        !gpio_is_ready_dt(&axis->nfault) ||
        !gpio_is_ready_dt(&axis->limit)) {
        printk("ERROR! %s GPIO PORT IS NOT READY\n", axis->name);
        return -1;
    }

    if (!spi_is_ready_dt(&axis->spi)) {
        printk("ERROR! %s SPI PORT IS NOT READY\n", axis->name);
        return -1;
    }

    // outputs start OFF (asleep, disabled, no step)
    gpio_pin_configure_dt(&axis->step, GPIO_OUTPUT_INACTIVE);
    gpio_pin_configure_dt(&axis->dir, GPIO_OUTPUT_INACTIVE);
    gpio_pin_configure_dt(&axis->ena, GPIO_OUTPUT_INACTIVE);
    gpio_pin_configure_dt(&axis->sleep, GPIO_OUTPUT_INACTIVE);

    // inputs: fault from the driver, limit switch
    gpio_pin_configure_dt(&axis->nfault, GPIO_INPUT);
    gpio_pin_configure_dt(&axis->limit, GPIO_INPUT);

    printk("%s is ready \n", axis->name);
    return 0;
}


/* ---------- wake up + configure + turn on / off ---------- */

int rot_axis_enable(const struct rot_axis *axis)
{
    uint8_t value;

    if (rot_estop) {
        printk("%s: not enabling, e-stop is active\n", axis->name);
        return -1;
    }

    gpio_pin_set_dt(&axis->sleep, 1);   // WAKE UPPP
    k_msleep(2);                        // give the chip time to wake before SPI

    if (drv_configure(axis) != 0) {
        printk("ERROR! %s failed to configure \n", axis->name);
        return -1;
    }

    if (rot_axis_fault(axis)) {
        printk("ERROR! %s has a fault \n", axis->name);
        return -1;
    }

    drv_write_reg(axis, DRV_REG_CTRL1, EN_OUT_BIT | CTRL1_DEFAULT);   // outputs on inside the chip
    gpio_pin_set_dt(&axis->ena, 1);                                  // and the physical ENABLE pin

    // read everything back to make sure the driver really took the settings
    drv_read_reg(axis, DRV_REG_CTRL1, &value);
    if (value != (EN_OUT_BIT | CTRL1_DEFAULT)) {
        printk("ERROR! %s CTRL1 readback 0x%02X \n", axis->name, value);
        rot_axis_disable(axis);
        return -1;
    }
    drv_read_reg(axis, DRV_REG_CTRL11, &value);
    if (value != axis->trq_dac) {
        printk("ERROR! %s current readback 0x%02X \n", axis->name, value);
        rot_axis_disable(axis);
        return -1;
    }
    drv_read_reg(axis, DRV_REG_CTRL13, &value);
    if (value != CTRL13_VREF_INT) {
        printk("ERROR! %s CTRL13 readback 0x%02X \n", axis->name, value);
        rot_axis_disable(axis);
        return -1;
    }
    drv_read_reg(axis, DRV_REG_FAULT, &value);
    if (value & FAULT_ANY_BIT) {
        printk("ERROR! %s FAULT register 0x%02X \n", axis->name, value);
        rot_axis_disable(axis);
        return -1;
    }

    printk("%s is enabled \n", axis->name);
    return 0;
}

void rot_axis_disable(const struct rot_axis *axis)
{
    gpio_pin_set_dt(&axis->ena, 0);     // ENABLE pin LOW = outputs off
}

/* outputs off + driver asleep. The motor stops holding. rot_axis_enable() wakes it again. */
void rot_axis_sleep(const struct rot_axis *axis)
{
    rot_axis_disable(axis);
    gpio_pin_set_dt(&axis->sleep, 0);   // nSLEEP low = sleep mode
    printk("%s is asleep \n", axis->name);
}

/* nFAULT is active low, so 1 here means FAULT */
bool rot_axis_fault(const struct rot_axis *axis)
{
    return gpio_pin_get_dt(&axis->nfault) == 1;
}


/* ---------- moving ---------- */

/* pulses per degree for THIS motor (depends on its stepping mode) */
static double steps_per_deg(const struct rot_axis *axis)
{
    return FULL_STEPS_PER_REV * axis->microsteps * GEAR_RATIO / 360.0;
}

/* set DIR for "+" (true) or "-" (false), flipped if this motor is inverted */
static void set_dir(const struct rot_axis *axis, bool positive)
{
    int dir = positive ? 1 : 0;

    if (axis->invert) {
        dir = !dir;
    }
    gpio_pin_set_dt(&axis->dir, dir);
    k_busy_wait(DIR_SETUP_US);
}

/* one short STEP pulse, then wait the rest of the step time */
static void one_step(const struct rot_axis *axis, uint32_t interval_us)
{
    gpio_pin_set_dt(&axis->step, 1);
    k_busy_wait(STEP_PULSE_US);
    gpio_pin_set_dt(&axis->step, 0);
    k_busy_wait(interval_us - STEP_PULSE_US);
}

/*
    how long to wait for pulse i out of total: half speed at both ends,
    sliding up to cruise speed over ramp_pulses, cruise in the middle.
*/
static uint32_t ramp_interval_us(int i, int total, uint32_t cruise_us, int ramp_pulses)
{
    int from_edge = MIN(i, total - 1 - i);
    uint32_t start_us = 2 * cruise_us;

    if (from_edge >= ramp_pulses) {
        return cruise_us;
    }
    return start_us - (start_us - cruise_us) * from_edge / ramp_pulses;
}

enum rot_move_result rot_axis_move(const struct rot_axis *axis, int steps, int dir,
                                   uint32_t step_interval_us, int *moved)
{
    enum rot_move_result result = ROT_MOVE_OK;
    uint32_t min_us = MIN_FULLSTEP_US / axis->microsteps;
    int ramp_pulses = RAMP_FULLSTEPS * axis->microsteps;
    int count = 0;

    if (step_interval_us < min_us) {            // max speed cap
        step_interval_us = min_us;
    }

    set_dir(axis, dir == 1);

    for (int i = 0; i < steps; i++) {
        if (rot_estop) {
            result = ROT_MOVE_ESTOP;
            break;
        }
        if (rot_axis_fault(axis)) {
            result = ROT_MOVE_FAULT;
            break;
        }
        if (ROT_USE_LIMIT_SWITCHES && gpio_pin_get_dt(&axis->limit) == 1) {
            result = ROT_MOVE_LIMIT;
            break;
        }
        one_step(axis, ramp_interval_us(i, steps, step_interval_us, ramp_pulses));
        count++;
    }

    k_msleep(SETTLE_MS);                        // let the motor stop shaking

    if (moved != NULL) {
        *moved = count;
    }
    return result;
}

enum rot_move_result rot_axis_move_deg(const struct rot_axis *axis, double degrees,
                                       double *moved_deg)
{
    double spd = steps_per_deg(axis);
    int steps = (int)(fabs(degrees) * spd + 0.5);              // degrees -> pulses, rounded
    uint32_t cruise_us = axis->fullstep_us / axis->microsteps;  // this motor's own speed
    int moved = 0;
    enum rot_move_result result = ROT_MOVE_OK;

    if (steps > 0) {
        result = rot_axis_move(axis, steps, (degrees >= 0) ? 1 : 0, cruise_us, &moved);
    }

    if (moved_deg != NULL) {
        *moved_deg = (degrees >= 0) ? moved / spd : -(moved / spd);
    }
    return result;
}

int rot_axis_home(const struct rot_axis *axis)
{
    double spd = steps_per_deg(axis);
    int max_steps = (int)(HOME_MAX_DEG * spd);
    int backoff_steps = (int)(HOME_BACKOFF_DEG * spd + 0.5);
    uint32_t home_us = 2 * axis->fullstep_us / axis->microsteps;   // half speed while homing

    set_dir(axis, axis->home_dir > 0);
    for (int i = 0; i < max_steps; i++) {
        if (rot_estop) {
            return -1;
        }
        if (gpio_pin_get_dt(&axis->limit) == 1) {
            // found it: back off the switch, and call that position 0
            set_dir(axis, axis->home_dir < 0);
            for (int j = 0; j < backoff_steps; j++) {
                one_step(axis, home_us);
            }
            k_msleep(SETTLE_MS);
            return 0;
        }
        if (rot_axis_fault(axis)) {
            return -1;
        }
        one_step(axis, home_us);
    }

    printk("%s: no limit switch found within %.0f deg\n", axis->name, HOME_MAX_DEG);
    return -1;
}


/* ---------- changing settings while running (used by the test files) ---------- */

int rot_axis_set_current(const struct rot_axis *axis, uint8_t trq_dac)
{
    uint8_t value;

    drv_write_reg(axis, DRV_REG_CTRL11, trq_dac);   // moving current
    drv_write_reg(axis, DRV_REG_CTRL10, trq_dac);   // holding current = same
    drv_read_reg(axis, DRV_REG_CTRL11, &value);
    return (value == trq_dac) ? 0 : -1;
}

int rot_axis_set_step_mode(const struct rot_axis *axis, uint8_t mode)
{
    uint8_t value;

    drv_write_reg(axis, DRV_REG_CTRL2, mode);
    drv_read_reg(axis, DRV_REG_CTRL2, &value);
    return ((value & 0x0F) == mode) ? 0 : -1;
}
