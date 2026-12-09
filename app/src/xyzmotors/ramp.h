#ifndef RAMP_H
#define RAMP_H

#include <stdbool.h>
#include <stdint.h>

/* ======================= ACCELERATION RAMP =======================
   a stepper can't jump from standstill straight to a fast speed: it stalls / buzzes.
   so every fast move goes:  start speed --(accelerate)--> target speed --(decelerate)--> start speed

   math: constant acceleration (D. Austin, "Generate stepper-motor speed profiles in real time").
   the next step interval comes from the last one, no sqrt:
       speeding up:   c(n) = c(n-1) - 2*c(n-1) / (4n+1)
       slowing down:  c(n-1) = c(n) + 2*c(n) / (4n-1)
   n = "ramp step": the speed at ramp step n is sqrt(2 * accel * n).
   we start at n0 (the ramp step that matches the start speed), not at 0.

   pure math, no Zephyr: stepgen.c calls it from the timer ISR, testing/ramp_test.c on a PC.
   intervals are kept in 1/256 us (Q8) so the small corrections don't round away. */

struct ramp {
    bool     active;        // false = this move is slow enough to just run at its speed
    uint32_t c_q8;          // current step interval (us * 256)
    uint32_t c_target_q8;   // cruise interval = the move's interval_us
    uint32_t c_start_q8;    // interval we start + end at
    uint32_t n;             // ramp step we're at right now
    uint32_t n0;            // ramp step of the start speed
    uint32_t rem;           // leftover of the last division, carried so fast steps don't round away
    int8_t   phase;         // +1 speeding up, -1 slowing down (rem resets when it flips)
};

/* target_us: the move's speed. start_us: speed the motor can start at with no ramp.
   accel: steps/s^2. a move slower than start_us (or accel 0) gets no ramp */
static inline void ramp_init(struct ramp *r, uint32_t target_us, uint32_t start_us, uint32_t accel) {
    r->c_target_q8 = target_us << 8;
    r->c_start_q8  = start_us << 8;
    r->active      = (accel > 0) && (target_us < start_us);
    r->rem         = 0;
    r->phase       = 0;

    if (!r->active) {
        r->c_q8 = r->c_target_q8;
        r->n = r->n0 = 0;
        return;
    }

    // n0 = v_start^2 / (2 * accel), v_start = 1e6 / start_us  (steps/s)
    uint64_t n0 = 1000000000000ULL / ((uint64_t)start_us * start_us * 2u * accel);
    r->n0   = (n0 < 1) ? 1 : (uint32_t)n0;
    r->n    = r->n0;
    r->c_q8 = r->c_start_q8;
}

/* interval (us) to wait before the NEXT step */
static inline uint32_t ramp_interval_us(const struct ramp *r) {
    return r->c_q8 >> 8;
}

/* call once after every step. remaining = steps still to go in this move.
   returns true if the interval changed (stepgen then reloads the timer) */
static inline bool ramp_next(struct ramp *r, uint32_t remaining) {
    if (!r->active) {
        return false;
    }

    uint32_t c = r->c_q8;

    if (r->n > r->n0 && remaining <= r->n - r->n0) {
        // just enough steps left to slow back down to the start speed: brake
        if (r->phase != -1) { r->phase = -1; r->rem = 0; }
        uint32_t den = 4u * r->n - 1u;
        uint32_t num = 2u * c + r->rem;
        c += num / den;
        r->rem = num % den;
        r->n--;
        if (c > r->c_start_q8) {
            c = r->c_start_q8;
        }
    } else if (c > r->c_target_q8) {
        // not at full speed yet: speed up
        if (r->phase != 1) { r->phase = 1; r->rem = 0; }
        r->n++;
        uint32_t den = 4u * r->n + 1u;
        uint32_t num = 2u * c + r->rem;
        c -= num / den;
        r->rem = num % den;
        if (c < r->c_target_q8) {
            c = r->c_target_q8;
        }
    }
    // else: cruising at the target speed

    if (c == r->c_q8) {
        return false;
    }
    r->c_q8 = c;
    return true;
}

#endif
