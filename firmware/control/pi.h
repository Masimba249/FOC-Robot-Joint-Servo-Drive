/**
 * @file pi.h
 * @brief Discrete PI controller with feed-forward and anti-windup clamping.
 */
#ifndef PI_H
#define PI_H

#include "foc_math.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float kp;       /**< Proportional gain. */
    float ki;       /**< Integral gain [1/s]. */
    float ts;       /**< Sample time [s]. */
    float integ;    /**< Integrator state (in output units). */
    float out;      /**< Last output. */
    bool  saturated;/**< True if the last output was clipped. */
} pi_t;

void pi_init(pi_t *pi, float kp, float ki, float ts);
void pi_reset(pi_t *pi);

/**
 * Run one controller step.
 *
 * Anti-windup: conditional integration. The integrator does not move further
 * into saturation, and it is itself bounded to [lo, hi].
 *
 * @param err  Reference minus feedback.
 * @param ff   Feed-forward added to the output.
 * @param lo   Lower output limit.
 * @param hi   Upper output limit.
 */
float pi_step(pi_t *pi, float err, float ff, float lo, float hi);

#ifdef __cplusplus
}
#endif

#endif /* PI_H */
