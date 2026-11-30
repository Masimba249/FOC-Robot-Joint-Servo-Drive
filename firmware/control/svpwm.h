/**
 * @file svpwm.h
 * @brief Space-vector PWM (min/max zero-sequence injection) and
 *        low-side shunt current reconstruction.
 */
#ifndef SVPWM_H
#define SVPWM_H

#include "foc_math.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Convert a stationary-frame voltage vector into three duty cycles.
 *
 * Uses min/max (common-mode) injection, which produces the same switching
 * pattern as classical sector-based SVPWM and gives a linear range of
 * |V| <= Vbus / sqrt(3).
 *
 * @param v_ab   Voltage vector [V].
 * @param vbus   DC-link voltage [V], must be > 0.
 * @param duty   Output duties in [0, 1] for phases a, b, c.
 * @return true if any duty had to be clipped (over-modulation).
 */
bool svpwm(const foc_ab_t *v_ab, float vbus, float duty[3]);

/** Maximum phase-voltage amplitude in the linear SVPWM range. */
static inline float svpwm_vmax(float vbus)
{
    return vbus * FOC_INV_SQRT3;
}

/**
 * Reconstruct three phase currents from three low-side shunts.
 *
 * At high modulation index the phase with the largest duty has the shortest
 * low-side on-time, so its shunt reading is unreliable. That phase is
 * replaced with minus the sum of the other two.
 *
 * @param i_meas     Measured shunt currents (offset-corrected) a, b, c [A].
 * @param duty_prev  Duties that were active while the ADC sampled.
 * @param out        Reconstructed phase currents.
 * @return index (0..2) of the phase that was reconstructed.
 */
uint8_t svpwm_reconstruct_currents(const float i_meas[3], const float duty_prev[3],
                                   foc_abc_t *out);

#ifdef __cplusplus
}
#endif

#endif /* SVPWM_H */
