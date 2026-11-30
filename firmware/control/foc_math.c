/**
 * @file foc_math.c
 * @brief Clarke/Park transforms, angle wrapping, sin/cos provider.
 */
#include "foc_math.h"

#include <math.h>

static foc_sincos_fn s_sincos = foc_sincos_soft;

float foc_wrap_pi(float x)
{
    x = fmodf(x + FOC_PI, FOC_TWO_PI);
    if (x < 0.0f) {
        x += FOC_TWO_PI;
    }
    return x - FOC_PI;
}

float foc_wrap_2pi(float x)
{
    x = fmodf(x, FOC_TWO_PI);
    if (x < 0.0f) {
        x += FOC_TWO_PI;
    }
    /* fmodf of a value just below 0 can return exactly 2*pi after the add. */
    if (x >= FOC_TWO_PI) {
        x -= FOC_TWO_PI;
    }
    return x;
}

void foc_sincos_soft(float theta, foc_sincos_t *out)
{
    out->s = sinf(theta);
    out->c = cosf(theta);
}

void foc_set_sincos_provider(foc_sincos_fn fn)
{
    s_sincos = (fn != NULL) ? fn : foc_sincos_soft;
}

void foc_sincos(float theta, foc_sincos_t *out)
{
    s_sincos(theta, out);
}

void foc_clarke3(const foc_abc_t *in, foc_ab_t *out)
{
    out->alpha = (2.0f * in->a - in->b - in->c) * (1.0f / 3.0f);
    out->beta  = (in->b - in->c) * FOC_INV_SQRT3;
}

void foc_clarke2(float ia, float ib, foc_ab_t *out)
{
    out->alpha = ia;
    out->beta  = (ia + 2.0f * ib) * FOC_INV_SQRT3;
}

void foc_park(const foc_ab_t *in, const foc_sincos_t *sc, foc_dq_t *out)
{
    out->d =  in->alpha * sc->c + in->beta * sc->s;
    out->q = -in->alpha * sc->s + in->beta * sc->c;
}

void foc_inv_park(const foc_dq_t *in, const foc_sincos_t *sc, foc_ab_t *out)
{
    out->alpha = in->d * sc->c - in->q * sc->s;
    out->beta  = in->d * sc->s + in->q * sc->c;
}

void foc_inv_clarke(const foc_ab_t *in, foc_abc_t *out)
{
    out->a = in->alpha;
    out->b = -0.5f * in->alpha + 0.5f * FOC_SQRT3 * in->beta;
    out->c = -0.5f * in->alpha - 0.5f * FOC_SQRT3 * in->beta;
}

void foc_lpf_init(foc_lpf_t *f, float cutoff_hz, float ts)
{
    const float rc = 1.0f / (FOC_TWO_PI * cutoff_hz);
    f->alpha = ts / (rc + ts);
    f->y = 0.0f;
}
