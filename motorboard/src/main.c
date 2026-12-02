#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <math.h>
#include "rot_motors.h"

/*
    this currently  moves pan + tilt acc to each face of the scanner, pauses, then the next face
      1) the IMU and distance sensor just print their readings on their own, havent included the interrupt mech yet
        (imu.c and distance_sensor.c)
      - it follows the order : TOP -> FRONT -> RIGHT -> BACK -> LEFT -> back to TOP, repeating
      - at each face: tilt moves first, then pan, then it holds for a bit

    !! POSITION 0 : the angles below are measured from wherever the pan and tilt are
    !! when the board starts. so Set the mechanism to pan 0 / tilt 0 before pressing RESET.

    status LED (PC5), is  on while a motor is moving, off while holding at a face
*/
#define PAN_AXIS            (&r2_axis)
#define TILT_AXIS           (&r1_axis)

/* limit switches: 0 = not connected (ignored), 1 = connected (a pressed switch stops that motor) */
#define USE_LIMIT_SWITCHES  0

/* (1 = full stepping, 4 = 1/4 microstepping), will mostly use microstepping */
#define MICROSTEPS          1
#define STEPS_PER_DEG       (200.0 * MICROSTEPS / 360.0)   // full stepping: 0.56 steps per degree

/* can set to 1 if a motor turns the wrong way for positive angles */
#define PAN_INVERT          0
#define TILT_INVERT         0

/* speed: the same smooth settings as before (scaled automatically if MICROSTEPS changes) */
#define CRUISE_INTERVAL_US  (20000 / MICROSTEPS)   // 15 RPM
#define START_INTERVAL_US   (40000 / MICROSTEPS)   // half speed at the start and end of a move
#define RAMP_STEPS          (15 * MICROSTEPS)      // steps spent speeding up, and again slowing down
#define STEP_PULSE_US       10                     // short, clean STEP pulse
#define SETTLE_MS           300                    // let the motor stop shaking after each move
#define PAUSE_AT_FACE_MS    5000                   // hold at each face, to read the sensors

/* each face : where pan and tilt need to be, in degrees from position 0 */
struct face {
    const char *name;
    double pan_deg;
    double tilt_deg;
};

static const struct face faces[] = {
    { "TOP",     0.0,  90.0 },
    { "FRONT",   0.0, -90.0 },
    { "RIGHT",  90.0, -90.0 },
    { "BACK",  180.0, -90.0 },
    { "LEFT",  270.0, -90.0 },
};
#define NUM_FACES (sizeof(faces) / sizeof(faces[0]))

#define USER_NODE DT_PATH(zephyr_user)
static const struct gpio_dt_spec armed_motor = GPIO_DT_SPEC_GET(USER_NODE, armed_motor_gpios);
static const struct gpio_dt_spec fw_status_led = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);

/* where pan and tilt are right now , in degrees they r counted from the steps sent */
static double pan_pos_deg = 0.0;
static double tilt_pos_deg = 0.0;

static void setup_failed(void)
{
    while (true) {                      // slow blink forever means setup failed
        gpio_pin_toggle_dt(&fw_status_led);
        k_msleep(500);
    }
}

/* how long to wait for step i of total its slow at both ends, cruise in the middle */
static uint32_t step_interval_us(int i, int total)
{
    int from_edge = MIN(i, total - 1 - i);

    if (from_edge >= RAMP_STEPS) {
        return CRUISE_INTERVAL_US;
    }
    return START_INTERVAL_US - (START_INTERVAL_US - CRUISE_INTERVAL_US) * from_edge / RAMP_STEPS;
}

/*
    move one motor by this many degrees (+ one direction ,  - the other direction )
    
    returns how many degrees it actually moved (less if a limit switch stopped it).
*/
static double move_axis(const struct rot_axis *axis, double degrees, int invert)
{
    int steps = (int)(fabs(degrees) * STEPS_PER_DEG + 0.5);   // degrees : steps , rounded
    int dir = (degrees >= 0) ? 1 : 0;
    int moved = 0;

    if (steps == 0) {
        return 0.0;                     // already there
    }
    if (invert) {
        dir = !dir;
    }

    gpio_pin_set_dt(&axis->dir, dir);
    k_busy_wait(1000);                   
    gpio_pin_set_dt(&fw_status_led, 1);  // LED is turned on  while moving

    for (int i = 0; i < steps; i++) {
        // this is only checked when the limit switches are actually connected
        if (USE_LIMIT_SWITCHES && gpio_pin_get_dt(&axis->limit) == 1) {
            printk("%s limit switch hit: stopped after %d of %d steps\n",
                   axis->name, moved, steps);
            break;
        }

        uint32_t interval = step_interval_us(i, steps);

        gpio_pin_set_dt(&axis->step, 1);
        k_busy_wait(STEP_PULSE_US);
        gpio_pin_set_dt(&axis->step, 0);
        k_busy_wait(interval - STEP_PULSE_US);
        moved++;
    }

    gpio_pin_set_dt(&fw_status_led, 0); // LED off
    k_msleep(SETTLE_MS);

    // convert the steps actually taken back into degrees, with the right sign
    double moved_deg = moved / STEPS_PER_DEG;
    return (degrees >= 0) ? moved_deg : -moved_deg;
}

/* move tilt, then pan, to a face, and keep track of where they ended up */
static void go_to_face(const struct face *f)
{
    printk("\n=== %s: pan %.0f deg, tilt %.0f deg ===\n", f->name, f->pan_deg, f->tilt_deg);

    tilt_pos_deg += move_axis(TILT_AXIS, f->tilt_deg - tilt_pos_deg, TILT_INVERT);
    pan_pos_deg += move_axis(PAN_AXIS, f->pan_deg - pan_pos_deg, PAN_INVERT);

    printk("At %s (pan %.1f deg, tilt %.1f deg). Holding %d s\n",
           f->name, pan_pos_deg, tilt_pos_deg, PAUSE_AT_FACE_MS / 1000);
}

int main(void)
{
    gpio_pin_configure_dt(&fw_status_led, GPIO_OUTPUT_INACTIVE);

    // ARMED_MOTOR (PA10) high before anything else
    if (!gpio_is_ready_dt(&armed_motor)) setup_failed();
    gpio_pin_configure_dt(&armed_motor, GPIO_OUTPUT_ACTIVE);
    k_msleep(5);

    // set up and turn on both motors (they hold position between moves)
    if (rot_axis_setup(TILT_AXIS) != 0) setup_failed();
    if (rot_axis_setup(PAN_AXIS) != 0) setup_failed();
    if (rot_axis_enable(TILT_AXIS) != 0) setup_failed();
    if (rot_axis_enable(PAN_AXIS) != 0) setup_failed();

    k_msleep(3000);   // let the sensors start up first
    printk("\n=== Face test: TOP -> FRONT -> RIGHT -> BACK -> LEFT, repeating ===\n");
    printk("Limit switches are %s\n", USE_LIMIT_SWITCHES ? "ON" : "OFF (not connected)");

    while (true) {
        for (int i = 0; i < (int)NUM_FACES; i++) {
            go_to_face(&faces[i]);
            k_msleep(PAUSE_AT_FACE_MS);   // hold here while the sensors read this face
        }
    }

    return 0;
}