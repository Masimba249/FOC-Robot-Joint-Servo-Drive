/**
 * @file pi.c
 * @brief Discrete PI controller.
 */
#include "pi.h"

void pi_init(pi_t *pi, float kp, float ki, float ts)
{
    pi->kp = kp;
    pi->ki = ki;
    pi->ts = ts;
    pi_reset(pi);
}

void pi_reset(pi_t *pi)
{
    pi->integ = 0.0f;
    pi->out = 0.0f;
    pi->saturated = false;
}

float pi_step(pi_t *pi, float err, float ff, float lo, float hi)
{
    const float prop = pi->kp * err;
    float integ = pi->integ + pi->ki * pi->ts * err;
    integ = foc_clampf(integ, lo, hi);

    float out = prop + integ + ff;
    bool sat = false;

    if (out > hi) {
        out = hi;
        sat = true;
        if (err > 0.0f) {
            integ = (pi->integ < integ) ? pi->integ : integ; /* don't wind up */
        }
    } else if (out < lo) {
        out = lo;
        sat = true;
        if (err < 0.0f) {
            integ = (pi->integ > integ) ? pi->integ : integ; /* don't wind down */
        }
    } else {
        /* linear region */
    }

    pi->integ = integ;
    pi->out = out;
    pi->saturated = sat;
    return out;
}
