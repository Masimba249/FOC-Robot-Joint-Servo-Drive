/**
 * @file foc.c
 * @brief Field-oriented current loop.
 */
#include "foc.h"
#include "svpwm.h"

#include <math.h>

void foc_init(foc_t *foc, const motor_params_t *motor, const foc_config_t *cfg)
{
    foc->motor = *motor;
    foc->cfg = *cfg;
    foc_update_gains(foc);
    foc_reset(foc);
}

void foc_update_gains(foc_t *foc)
{
    const float wc = FOC_TWO_PI * foc->cfg.bandwidth_hz;
    pi_init(&foc->pi_d, foc->motor.ld * wc, foc->motor.rs * wc, foc->cfg.ts);
    pi_init(&foc->pi_q, foc->motor.lq * wc, foc->motor.rs * wc, foc->cfg.ts);
}

void foc_reset(foc_t *foc)
{
    pi_reset(&foc->pi_d);
    pi_reset(&foc->pi_q);
    foc->i_ref.d = 0.0f;
    foc->i_ref.q = 0.0f;
    for (int i = 0; i < 3; i++) {
        foc->duty_prev[i] = 0.5f;
        foc->out.duty[i] = 0.5f;
    }
    foc->out.i_dq.d = 0.0f;
    foc->out.i_dq.q = 0.0f;
    foc->out.v_dq.d = 0.0f;
    foc->out.v_dq.q = 0.0f;
    foc->out.saturated = false;
}

/* Shared front end: currents -> d/q. */
static void measure_dq(foc_t *foc, const foc_input_t *in, const foc_sincos_t *sc,
                       foc_dq_t *i_dq)
{
    foc_abc_t iabc;
    foc_ab_t iab;
    (void)svpwm_reconstruct_currents(in->i_meas, foc->duty_prev, &iabc);
    foc_clarke3(&iabc, &iab);
    foc_park(&iab, sc, i_dq);
}

/* Shared back end: d/q voltage -> duties. */
static void modulate(foc_t *foc, const foc_input_t *in, const foc_sincos_t *sc,
                     const foc_dq_t *v_dq, foc_output_t *out)
{
    foc_ab_t vab;
    foc_inv_park(v_dq, sc, &vab);
    const bool clipped = svpwm(&vab, in->vbus, out->duty);
    out->saturated = out->saturated || clipped;
    out->v_dq = *v_dq;
    for (int i = 0; i < 3; i++) {
        foc->duty_prev[i] = out->duty[i];
    }
    foc->out = *out;
}

void foc_step(foc_t *foc, const foc_input_t *in, foc_output_t *out)
{
    foc_sincos_t sc;
    foc_sincos(in->theta_e, &sc);

    foc_dq_t i_dq;
    measure_dq(foc, in, &sc, &i_dq);
    out->i_dq = i_dq;

    /* Cross-coupling feed-forward (back-EMF and L*omega*i terms). */
    float ff_d = 0.0f;
    float ff_q = 0.0f;
    if (foc->cfg.decoupling) {
        ff_d = -in->omega_e * foc->motor.lq * i_dq.q;
        ff_q =  in->omega_e * (foc->motor.ld * i_dq.d + foc->motor.psi_m);
    }

    /* Voltage circle: d axis has priority, q gets what is left. */
    const float vmax = svpwm_vmax(in->vbus) * foc->cfg.vlimit_ratio;
    foc_dq_t v;
    v.d = pi_step(&foc->pi_d, foc->i_ref.d - i_dq.d, ff_d, -vmax, vmax);
    const float vq_max = sqrtf(fmaxf(vmax * vmax - v.d * v.d, 0.0f));
    v.q = pi_step(&foc->pi_q, foc->i_ref.q - i_dq.q, ff_q, -vq_max, vq_max);

    out->saturated = foc->pi_d.saturated || foc->pi_q.saturated;
    modulate(foc, in, &sc, &v, out);
}

void foc_step_voltage(foc_t *foc, const foc_input_t *in, const foc_dq_t *v_dq,
                      foc_output_t *out)
{
    foc_sincos_t sc;
    foc_sincos(in->theta_e, &sc);

    foc_dq_t i_dq;
    measure_dq(foc, in, &sc, &i_dq);
    out->i_dq = i_dq;

    const float vmax = svpwm_vmax(in->vbus) * foc->cfg.vlimit_ratio;
    foc_dq_t v = *v_dq;
    const float mag = sqrtf(v.d * v.d + v.q * v.q);
    out->saturated = false;
    if (mag > vmax) {
        const float k = vmax / mag;
        v.d *= k;
        v.q *= k;
        out->saturated = true;
    }
    modulate(foc, in, &sc, &v, out);
}
