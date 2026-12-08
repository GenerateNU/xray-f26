#ifndef RUN_MODE_H
#define RUN_MODE_H

/* ======================= RUN MODE: ONE switch for how the board homes =======================
   the playbooks in app/modes/ (JOGGING.md, PRE-ASSEMBLE.md, ASSEMBLE.md) set RUN_MODE.

   MODE_JOGGING:      no homing at all. HOME just powers the drivers up + replies HOMED.
                      JOG works, SCAN starts from wherever the gantry is sitting.
   MODE_PRE_ASSEMBLE: HOME homes X then Y. Z is NOT homed: set its height by JOGGING. wherever Z is
                      when a SCAN starts = the scan height (no soft limits on Z). JOG works on all 3 axes.
   MODE_ASSEMBLE:     HOME homes Z, then X, then Y. full testing.

   in EVERY mode: limit switches stop motion + back the axis off the switch, the e-stop stops
   everything, and the app recovers with RESET (or HOME). see APP_PROTOCOL.md */

#define MODE_JOGGING       1
#define MODE_PRE_ASSEMBLE  2
#define MODE_ASSEMBLE      3

#define RUN_MODE           MODE_JOGGING

#if RUN_MODE != MODE_JOGGING && RUN_MODE != MODE_PRE_ASSEMBLE && RUN_MODE != MODE_ASSEMBLE
#error "RUN_MODE must be MODE_JOGGING, MODE_PRE_ASSEMBLE or MODE_ASSEMBLE"
#endif

#define SKIP_HOMING        (RUN_MODE == MODE_JOGGING)     // 1 = HOME doesn't move anything
#define HOME_Z             (RUN_MODE == MODE_ASSEMBLE)    // 1 = HOME homes Z too

#define RUN_MODE_NAME      (RUN_MODE == MODE_JOGGING      ? "JOGGING" : \
                            RUN_MODE == MODE_PRE_ASSEMBLE ? "PRE-ASSEMBLE" : "ASSEMBLE")

#endif
