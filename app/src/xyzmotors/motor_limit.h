#ifndef MOTOR_LIMIT_H
#define MOTOR_LIMIT_H

#include <stdbool.h>
#include <stdint.h>
#include "stepgen.h"          // for enum axis_id
#include "run_mode.h"         // USE_REAL_DIMENSIONS follows RUN_MODE

/* which DIR value moves each axis TOWARD its limit switch (= the home end).
   TODO (confirm on the gantry): JOG each axis "dir 0" ~100 steps, hand on the e-stop,
   and check it moves toward its switch. homing + the "pressed switch" check use these */
#define LIMIT_TOWARD_DIR_X  1   // X: dir 1 = toward its switch (set 2026-12-08)
#define LIMIT_TOWARD_DIR_Y  1   // Y: dir 1 = toward its switch (set 2026-12-08)
#define LIMIT_TOWARD_DIR_Z  0

/* ======================= TEST vs REAL AXIS SIZES =======================
   0 = TEST: axis lengths unknown. no soft max (only the home switch protects each axis),
       and homing gives up after the long fallback distance (~2.5 m X/Y, ~1.5 m Z).
       use this while checking the homing logic.
   1 = REAL: the machine's axis lengths (AXIS_LENGTH_*_MM in motor_limit.c).
       after HOME, a move past the far end is refused (ERR SOFT_LIMIT / ERR REFUSED),
       and homing gives up after ~1.1x the axis length instead of the fallback.
   speeds + face sizes are the same in both: only the axis lengths change */
#define USE_REAL_DIMENSIONS (RUN_MODE != MODE_JOGGING)   // real lengths only where HOME really homes (PRE-ASSEMBLE / ASSEMBLE)

/* WHEN A LIMIT SWITCH FIRES (any mode): the ISR stops the move, main sends "LIMIT <axis>",
   waits LIMIT_PAUSE_MS, nudges that axis LIMIT_NUDGE_MM AWAY from its switch, then goes back to
   waiting for commands. no ERROR, motors stay on, every direction jogs */
#define LIMIT_PAUSE_MS     3000     // stand still this long after the hit
#define LIMIT_NUDGE_MM     5.0f     // then move this far away from the switch

int  limits_init(void);                    // set up the 3 limit switch interrupts (call after axis_setup)
bool limit_is_hit(enum axis_id axis);      // did THIS axis's switch fire? (flag from the ISR)
void limit_clear(enum axis_id axis);       // reset one axis's flag
bool limit_any_hit(void);                  // did ANY switch fire? (for the scan)

bool limit_is_pressed(enum axis_id axis);  // is the switch pressed RIGHT NOW? (live pin, after its ~0.5 s filter)
int  limit_toward_dir(enum axis_id axis);  // DIR value that moves this axis toward its switch

/* SWITCH REPORT to the app, one line per switch: "SWITCH X HIGH PRESSED" / "SWITCH Y LOW FREE".
   HIGH/LOW = the raw pin level, PRESSED/FREE = what the firmware makes of it (polarity in mainboard.dts).
   limit_report_changes(): call every main loop, sends a line only when a switch changed.
   limit_report_all():     sends all three now (the SWITCHES command) */
void limit_report_changes(void);
void limit_report_all(void);

/* SOFT LIMITS: how far each axis may go from its homed zero, in steps.
   0 = length unknown: no soft max on that axis (see AXIS_TRAVEL_MM in motor_limit.c) */
int32_t limit_soft_max(enum axis_id axis);

int  estop_init(void);                     // call AFTER motor_power() succeeds
bool estop_triggered(void);                // did the e-stop fire?
void estop_clear(void);                    // reset the flag

#endif
