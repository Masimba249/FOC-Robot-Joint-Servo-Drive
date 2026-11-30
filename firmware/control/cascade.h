/**
 * @file cascade.h
 * @brief Outer loops of the cascade: speed PI and position P controller.
 *
 * Mechanical units: angles in rad, speeds in rad/s, currents in A.
 */
#ifndef CASCADE_H
#define CASCADE_H

#include "foc_math.h"
#include "pi.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Speed controller: PI on mechanical speed with LPF and acceleration FF. */
typedef struct {
    pi_t pi;
    foc_lpf_t lpf;          /**< Low-pass filter on the speed estimate. */
    float iq_limit;         /**< Output clamp [A]. */
    float accel_ff_gain;    /**< J / Kt [A per rad/s^2]. 0 disables. */
    float omega_filt;       /**< Last filtered speed [rad/s]. */
} speed_ctrl_t;

void speed_ctrl_init(speed_ctrl_t *sc, float kp, float ki, float ts,
                     float lpf_hz, float iq_limit);
void speed_ctrl_reset(speed_ctrl_t *sc);

/**
 * Compute gains for a target bandwidth from inertia and torque constant.
 * kp = J*wc/Kt, ki = kp*wc/4 (PI zero a factor 4 below crossover).
 */
void speed_ctrl_tune(float inertia, float kt, float bandwidth_hz,
                     float *kp, float *ki);

/**
 * @param omega_ref   Speed reference [rad/s].
 * @param omega_meas  Measured (observer) speed [rad/s].
 * @param accel_ref   Acceleration reference for feed-forward [rad/s^2].
 * @param iq_ff       Additional current feed-forward [A] (e.g. friction).
 * @return q-axis current reference [A].
 */
float speed_ctrl_step(speed_ctrl_t *sc, float omega_ref, float omega_meas,
                      float accel_ref, float iq_ff);

/** Position controller: P with velocity feed-forward. */
typedef struct {
    float kp;          /**< [1/s]. */
    float vel_limit;   /**< [rad/s]. */
} pos_ctrl_t;

void pos_ctrl_init(pos_ctrl_t *pc, float bandwidth_hz, float vel_limit);

/**
 * @param err_rad   Position error (reference - actual) [rad].
 * @param vel_ff    Velocity feed-forward from the trajectory [rad/s].
 * @return speed reference [rad/s].
 */
float pos_ctrl_step(const pos_ctrl_t *pc, float err_rad, float vel_ff);

/** Torque constant of a PMSM: Kt = 1.5 * pole_pairs * psi_m. */
static inline float motor_kt(uint8_t pole_pairs, float psi_m)
{
    return 1.5f * (float)pole_pairs * psi_m;
}

#ifdef __cplusplus
}
#endif

#endif /* CASCADE_H */
