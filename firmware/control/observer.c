/**
 * @file observer.c
 * @brief PLL speed observer and multi-turn accumulator.
 */
#include "observer.h"

void pll_init(pll_t *pll, float bandwidth_hz, float ts)
{
    const float wn = FOC_TWO_PI * bandwidth_hz;
    const float zeta = 1.0f;
    pll->kp = 2.0f * zeta * wn;
    pll->ki = wn * wn;
    pll->ts = ts;
    pll_reset(pll, 0.0f);
}

void pll_reset(pll_t *pll, float theta)
{
    pll->theta = foc_wrap_2pi(theta);
    pll->omega = 0.0f;
    pll->omega_int = 0.0f;
}

float pll_step(pll_t *pll, float theta_meas)
{
    /* Predict to the current sample, then correct (type-2 loop: zero
     * steady-state angle error at constant speed). */
    pll->theta = foc_wrap_2pi(pll->theta + pll->omega * pll->ts);
    const float err = foc_wrap_pi(theta_meas - pll->theta);
    pll->omega_int += pll->ki * pll->ts * err;
    pll->omega = pll->omega_int + pll->kp * err;
    return pll->omega;
}

void multiturn_init(multiturn_t *mt, uint16_t counts_per_rev)
{
    mt->counts_per_rev = counts_per_rev;
    mt->last_raw = 0U;
    mt->position = 0;
    mt->initialised = false;
}

int32_t multiturn_update(multiturn_t *mt, uint16_t raw)
{
    const uint32_t mask = (uint32_t)mt->counts_per_rev - 1U;
    raw = (uint16_t)(raw & mask);

    if (!mt->initialised) {
        mt->last_raw = raw;
        mt->position = (int32_t)raw;
        mt->initialised = true;
        return mt->position;
    }

    /* Shortest signed difference modulo counts_per_rev. */
    int32_t delta = (int32_t)(((uint32_t)raw - (uint32_t)mt->last_raw) & mask);
    if (delta >= (int32_t)(mt->counts_per_rev / 2U)) {
        delta -= (int32_t)mt->counts_per_rev;
    }
    mt->last_raw = raw;
    /* Wraps modulo 2^32 like a CiA 402 position counter. */
    mt->position = (int32_t)((uint32_t)mt->position + (uint32_t)delta);
    return mt->position;
}

void multiturn_set(multiturn_t *mt, int32_t position)
{
    mt->position = position;
}
