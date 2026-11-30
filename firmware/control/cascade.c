/**
 * @file cascade.c
 * @brief Speed and position controllers.
 */
#include "cascade.h"

void speed_ctrl_init(speed_ctrl_t *sc, float kp, float ki, float ts,
                     float lpf_hz, float iq_limit)
{
    pi_init(&sc->pi, kp, ki, ts);
    foc_lpf_init(&sc->lpf, lpf_hz, ts);
    sc->iq_limit = iq_limit;
    sc->accel_ff_gain = 0.0f;
    sc->omega_filt = 0.0f;
}

void speed_ctrl_reset(speed_ctrl_t *sc)
{
    pi_reset(&sc->pi);
    sc->lpf.y = 0.0f;
    sc->omega_filt = 0.0f;
}

void speed_ctrl_tune(float inertia, float kt, float bandwidth_hz,
                     float *kp, float *ki)
{
    const float wc = FOC_TWO_PI * bandwidth_hz;
    *kp = inertia * wc / kt;
    *ki = *kp * wc * 0.25f;
}

float speed_ctrl_step(speed_ctrl_t *sc, float omega_ref, float omega_meas,
                      float accel_ref, float iq_ff)
{
    sc->omega_filt = foc_lpf_step(&sc->lpf, omega_meas);
    const float ff = sc->accel_ff_gain * accel_ref + iq_ff;
    return pi_step(&sc->pi, omega_ref - sc->omega_filt, ff,
                   -sc->iq_limit, sc->iq_limit);
}

void pos_ctrl_init(pos_ctrl_t *pc, float bandwidth_hz, float vel_limit)
{
    pc->kp = FOC_TWO_PI * bandwidth_hz;
    pc->vel_limit = vel_limit;
}

float pos_ctrl_step(const pos_ctrl_t *pc, float err_rad, float vel_ff)
{
    return foc_clampf(pc->kp * err_rad + vel_ff, -pc->vel_limit, pc->vel_limit);
}
