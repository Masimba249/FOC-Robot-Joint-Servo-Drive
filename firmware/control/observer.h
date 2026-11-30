/**
 * @file observer.h
 * @brief PLL speed observer and multi-turn position accumulator.
 */
#ifndef OBSERVER_H
#define OBSERVER_H

#include "foc_math.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Type-2 PLL tracking observer on a wrapped angle.
 *
 * Tracks theta with zero steady-state error for constant speed and gives a
 * speed estimate that is much smoother than differentiating the encoder.
 */
typedef struct {
    float kp;
    float ki;
    float ts;
    float theta;      /**< Estimated angle [0, 2pi). */
    float omega;      /**< Estimated speed [rad/s]. */
    float omega_int;  /**< Integrator (speed) state. */
} pll_t;

/**
 * @param bandwidth_hz Natural frequency of the tracking loop.
 * @param ts           Sample time.
 * Damping is fixed at zeta = 1 (critically damped).
 */
void pll_init(pll_t *pll, float bandwidth_hz, float ts);

/** Reset the observer to a known angle with zero speed. */
void pll_reset(pll_t *pll, float theta);

/** Update with a measured angle [rad]. Returns the speed estimate. */
float pll_step(pll_t *pll, float theta_meas);

/**
 * Multi-turn position accumulator for an absolute single-turn encoder.
 * Position is in encoder increments (CiA 402 "position actual value").
 */
typedef struct {
    uint16_t counts_per_rev;  /**< Must be a power of two (e.g. 16384). */
    uint16_t last_raw;
    int32_t  position;
    bool     initialised;
} multiturn_t;

void multiturn_init(multiturn_t *mt, uint16_t counts_per_rev);

/** Feed a raw single-turn reading; returns the accumulated position. */
int32_t multiturn_update(multiturn_t *mt, uint16_t raw);

/** Re-reference the accumulated position (homing). */
void multiturn_set(multiturn_t *mt, int32_t position);

#ifdef __cplusplus
}
#endif

#endif /* OBSERVER_H */
