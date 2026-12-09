/* host test for src/xyzmotors/ramp.h (no board needed)
   build + run:  cc -std=c11 -Wall -I../src/xyzmotors ramp_test.c -lm -o /tmp/ramp_test && /tmp/ramp_test
   walks each move the way stepgen's ISR does and checks the speed profile */
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "ramp.h"

static int failures = 0;
#define CHECK(cond, ...) do { if (!(cond)) { printf("  FAIL: " __VA_ARGS__); printf("\n"); failures++; } } while (0)

static void run(const char *name, uint32_t steps, uint32_t target_us, uint32_t start_us, uint32_t accel) {
    struct ramp r;
    ramp_init(&r, target_us, start_us, accel);

    uint32_t *iv = malloc(steps * sizeof *iv);
    double   *fine = malloc(steps * sizeof *fine);   // exact interval (Q8), before the timer rounds it to 1 us
    uint64_t t = 0;
    for (uint32_t done = 0; done < steps; done++) {
        iv[done] = ramp_interval_us(&r);       // wait this long, then step
        fine[done] = r.c_q8 / 256.0;
        t += iv[done];
        if (done + 1 < steps) {
            ramp_next(&r, steps - (done + 1));
        }
    }

    uint32_t min = iv[0], ramp_up = 0;
    for (uint32_t i = 0; i < steps; i++) if (iv[i] < min) min = iv[i];
    while (ramp_up < steps && iv[ramp_up] != min) ramp_up++;     // steps until top speed

    // worst speed change over any 8 steps, as an acceleration (steps/s^2).
    // (8, not 1: a single step at 10k steps/s is a fraction of a Q8 unit, so 1-step slopes are noise)
    const uint32_t W = 8;
    double worst_a = 0;
    for (uint32_t i = W; i < steps; i++) {
        double v0 = 1e6 / fine[i - W], v1 = 1e6 / fine[i], dt = 0;
        for (uint32_t k = i - W; k < i; k++) dt += fine[k] / 1e6;
        double a = fabs(v1 - v0) / dt;
        if (a > worst_a) worst_a = a;
    }

    double flat = (double)steps * target_us / 1e6;
    // physics: top speed = min(target, sqrt(v_start^2 + 2*a*half the move))
    double vs = 1e6 / start_us, vt = 1e6 / target_us;
    double vpeak = sqrt(vs * vs + 2.0 * accel * (steps / 2.0));
    if (vpeak > vt) vpeak = vt;
    double got_peak = 1e6 / min;

    printf("%-34s %6u steps  first %5u  last %5u  fastest %5u us  ramp %4u steps  %.3f s (no ramp %.3f s)  worst accel %.0f  peak %.0f/%.0f steps/s\n",
           name, steps, iv[0], iv[steps - 1], min, ramp_up, t / 1e6, flat, worst_a, got_peak, r.active ? vpeak : vt);

    if (r.active) {
        CHECK(iv[0] == start_us, "first interval %u != start %u", iv[0], start_us);
        CHECK(iv[steps - 1] >= start_us * 9 / 10, "last interval %u: didn't slow down near start %u", iv[steps - 1], start_us);
        CHECK(min >= target_us, "went faster than target (%u < %u)", min, target_us);
        CHECK(worst_a < accel * 1.15, "accel spike %.0f > %u", worst_a, accel);
        if (steps > 4) CHECK(fabs(got_peak - vpeak) / vpeak < 0.05, "peak speed %.0f, physics says %.0f", got_peak, vpeak);
        for (uint32_t i = 0; i < steps; i++) {
            CHECK(iv[i] <= start_us && iv[i] >= target_us, "step %u interval %u out of range", i, iv[i]);
            if (iv[i] > start_us || iv[i] < target_us) break;
        }
        // speeds up, (cruises), slows down: never speeds up again after it started braking
        int braking = 0;
        for (uint32_t i = 1; i < steps; i++) {
            if (iv[i] > iv[i - 1]) braking = 1;
            else if (braking && iv[i] < iv[i - 1]) { CHECK(0, "sped up again at step %u", i); break; }
        }
    } else {
        for (uint32_t i = 0; i < steps; i++) {
            if (iv[i] != target_us) { CHECK(0, "unramped move changed speed at step %u", i); break; }
        }
    }
    free(iv);
    free(fine);
}

int main(void) {
    // 1/4 step values, same as stepgen.c ramp_cfg + the intervals the code uses
    const uint32_t XY_START = 2000, XY_ACC = 5000, Z_START = 2000, Z_ACC = 10000;

    run("X jog 8000 @500 (max jog)",        8000, 500,  XY_START, XY_ACC);
    run("X jog 400 @500 (short)",           400,  500,  XY_START, XY_ACC);
    run("X jog 50 @500 (tiny, triangle)",   50,   500,  XY_START, XY_ACC);
    run("X jog 1 @500",                     1,    500,  XY_START, XY_ACC);
    run("X jog 2 @500",                     2,    500,  XY_START, XY_ACC);
    run("Y step-over 200 @500 (face 1)",    200,  500,  XY_START, XY_ACC);
    run("Y sweep 6000 @500 (face 3)",       6000, 500,  XY_START, XY_ACC);
    run("X sweep 6000 @3142 (no ramp)",     6000, 3142, XY_START, XY_ACC);
    run("X travel 1000 @6284 (no ramp)",    1000, 6284, XY_START, XY_ACC);
    run("X home approach @19600 (no ramp)", 500,  19600, XY_START, XY_ACC);
    run("Z travel 20000 @266",              20000, 266, Z_START, Z_ACC);
    run("Z step-over 4700 @1000",           4700, 1000, Z_START, Z_ACC);
    run("Z jog 3000 @500",                  3000, 500,  Z_START, Z_ACC);
    run("Z home approach 50000 @830",       50000, 830, Z_START, Z_ACC);
    run("X @20 us (stepgen minimum)",       20000, 20,  XY_START, XY_ACC);
    // full step (STEP_US x4, STEPS /4)
    run("FULL: X jog 2000 @2000",           2000, 2000, 8000, 1250);
    run("FULL: Z travel 5000 @1064",        5000, 1064, 8000, 2500);

    printf(failures ? "\n%d FAILURE(S)\n" : "\nall ramp checks passed\n", failures);
    return failures != 0;
}
