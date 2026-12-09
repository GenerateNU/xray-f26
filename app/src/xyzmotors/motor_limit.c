#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include "motors.h"
#include "stepgen.h"
#include "motor_limit.h"
#include "motion_planner.h"
#include "raster.h"             // mm_to_steps
#include "serial_conn.h"        // serial_conn_reply (switch report to the app)
#include <stdio.h>

#define USER_NODE DT_PATH(zephyr_user)


static const struct axis *const axes[AXIS_COUNT] = { &x_axis, &y_axis, &z_axis };

static const struct gpio_dt_spec estop_pin = GPIO_DT_SPEC_GET(USER_NODE, estop_pin_gpios);

static volatile bool limit_hit[AXIS_COUNT] = { false, false, false };
static struct gpio_callback limit_cb[AXIS_COUNT];     // one callback "ticket" per switch

static const int toward_dir[AXIS_COUNT] = { LIMIT_TOWARD_DIR_X, LIMIT_TOWARD_DIR_Y, LIMIT_TOWARD_DIR_Z };

/* REAL AXIS LENGTHS (mm): switch to far end, as measured on the machine.
   ASSUMES these are how far the CARRIAGE can travel, not the outside size of the frame.
   if they're frame sizes, the real travel is shorter: lower them or the soft max is too far */
#define AXIS_LENGTH_X_MM   1150.0f    // total travel (2026-12-08)
#define AXIS_LENGTH_Y_MM   1900.0f
#define AXIS_LENGTH_Z_MM    850.0f

#define HOME_PULLOFF_MM      10.0f   // the homed zero sits this far off the switch (homing.c backoff_steps)
#define FAR_END_MARGIN_MM    10.0f   // stop this short of the far end

/* AXIS TRAVEL (mm): usable distance from the homed zero to the far end, minus the margin.
   0 = unknown: no soft max on that axis, and homing keeps its old (very long) step limit.
   USE_REAL_DIMENSIONS (motor_limit.h) picks TEST (all 0) or REAL */
#define USABLE_MM(len)  ((len) - HOME_PULLOFF_MM - FAR_END_MARGIN_MM)

#if USE_REAL_DIMENSIONS
static const float AXIS_TRAVEL_MM[AXIS_COUNT] = {
    USABLE_MM(AXIS_LENGTH_X_MM),   // X: 1130 mm
    USABLE_MM(AXIS_LENGTH_Y_MM),   // Y: 1880 mm
    USABLE_MM(AXIS_LENGTH_Z_MM),   // Z:  830 mm
};
#else
static const float AXIS_TRAVEL_MM[AXIS_COUNT] = {
    0.0f,   // X  (TEST: unknown)
    0.0f,   // Y
    0.0f,   // Z
};
#endif

/*
    HOW THE SWITCHES PROTECT THE AXES
    1. limit_isr (below): fires on the edge to "pressed", stops stepping right away,
       flags the axis. a scan / jog that hits a switch ends -> ERR LIMIT -> ERROR.
    2. edge only: an axis already SITTING on its switch gives no new edge. so before
       every move, motion_planner refuses to move an axis TOWARD a pressed switch
       (limit_is_pressed, live pin). homing pulls off the switch before zeroing for
       the same reason.
    3. one switch per axis (home end only): the far end is protected by the soft max
       (limit_soft_max), active only once the board is really homed.
    CAREFUL: the switch takes ~0.5 s to report "pressed" (its filter). the axis keeps
    moving that long: ~78 mm at jog speed (157 mm/s), ~12 mm at scan speed,
    ~2 mm while homing. measure the real delay before trusting fast moves near a switch.
*/
/* runs the instant a switch reports "pressed" (after its ~0.5 s filter) */
static void limit_isr(const struct device *dev, struct gpio_callback *cb, uint32_t pins) {
    for (int i = 0; i < AXIS_COUNT; i++) {
        // which switch was it? same port AND same pin
        if (dev == axes[i]->limit.port && (pins & BIT(axes[i]->limit.pin))) {
            limit_hit[i] = true;                    
        }
    }
    stepgen_stop();                                          
}

int limits_init(void) {
    for (int i = 0; i < AXIS_COUNT; i++) {
        const struct gpio_dt_spec *sw = &axes[i]->limit;

        gpio_pin_configure_dt(sw, GPIO_INPUT);
        gpio_pin_interrupt_configure_dt(sw, GPIO_INT_EDGE_TO_ACTIVE);   // fire on "pressed"
        gpio_init_callback(&limit_cb[i], limit_isr, BIT(sw->pin));
        gpio_add_callback(sw->port, &limit_cb[i]);
    }
    return 0;
}

bool limit_is_hit(enum axis_id axis) { return limit_hit[axis]; }
void limit_clear(enum axis_id axis)  { limit_hit[axis] = false; }

bool limit_any_hit(void) {
    return limit_hit[AXIS_X] || limit_hit[AXIS_Y] || limit_hit[AXIS_Z];
}

bool limit_is_pressed(enum axis_id axis) {
    return gpio_pin_get_dt(&axes[axis]->limit) == 1;     // 1 = active = pressed (polarity set in mainboard.dts)
}

/* ======================= SWITCH REPORT (to the app) ======================= */
static const char axis_name[AXIS_COUNT] = { 'X', 'Y', 'Z' };
static int last_raw[AXIS_COUNT] = { -1, -1, -1 };      // -1 = not reported yet

static void report_one(int a, int raw) {
    char line[40];
    bool pressed = gpio_pin_get_dt(&axes[a]->limit) == 1;
    snprintf(line, sizeof(line), "SWITCH %c %s %s\n",
             axis_name[a], raw ? "HIGH" : "LOW", pressed ? "PRESSED" : "FREE");
    serial_conn_reply(line);
    printk("%s", line);                                // debug UART too
}

void limit_report_changes(void) {
    for (int a = 0; a < AXIS_COUNT; a++) {
        int raw = gpio_pin_get_raw(axes[a]->limit.port, axes[a]->limit.pin);  // physical level, ignores ACTIVE_HIGH/LOW
        if (raw < 0 || raw == last_raw[a]) {
            continue;
        }
        last_raw[a] = raw;
        report_one(a, raw);
    }
}

void limit_report_all(void) {
    for (int a = 0; a < AXIS_COUNT; a++) {
        int raw = gpio_pin_get_raw(axes[a]->limit.port, axes[a]->limit.pin);
        if (raw < 0) {
            continue;
        }
        last_raw[a] = raw;
        report_one(a, raw);
    }
}

int limit_toward_dir(enum axis_id axis) {
    return toward_dir[axis];
}

int32_t limit_soft_max(enum axis_id axis) {
    if (AXIS_TRAVEL_MM[axis] <= 0.0f) {
        return 0;                                        // unknown length: no soft max
    }
    return mm_to_steps(axis, AXIS_TRAVEL_MM[axis]);
}

/* ======================= E-STOP ======================= */



static struct gpio_callback estop_cb;
static volatile bool estop_hit = false;

static void estop_isr(const struct device *dev, struct gpio_callback *cb, uint32_t pins) {
    // safe_trigger() turning MOTION_EN off ALSO pulls ESTOP_STATUS low (no permission = "not OK").
    // that's our own shutdown, not the button: ignore it. safe_trigger() clears "powered"
    // BEFORE it drops MOTION_EN, so this check catches it. (power_up re-checks the pins itself.)
    if (!motors_powered()) {
        return;
    }
    motion_planner_stop();                  // stop pulsing + end any scan
    estop_hit = true;        // tell main
}

int estop_init(void) {
    if (!gpio_is_ready_dt(&estop_pin)) {
        return -1;
    }
    gpio_pin_configure_dt(&estop_pin, GPIO_INPUT);
    gpio_pin_interrupt_configure_dt(&estop_pin, GPIO_INT_EDGE_TO_INACTIVE);   // OK (high) → e-stopped (low)
    gpio_init_callback(&estop_cb, estop_isr, BIT(estop_pin.pin));
    gpio_add_callback(estop_pin.port, &estop_cb);
    return 0;
}

bool estop_triggered(void) { return estop_hit; }
void estop_clear(void)     { estop_hit = false; }