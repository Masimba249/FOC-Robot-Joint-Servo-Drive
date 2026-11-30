/**
 * @file svpwm.c
 * @brief Space-vector PWM and current reconstruction.
 */
#include "svpwm.h"

bool svpwm(const foc_ab_t *v_ab, float vbus, float duty[3])
{
    foc_abc_t v;
    foc_inv_clarke(v_ab, &v);

    float vmax = v.a;
    float vmin = v.a;
    if (v.b > vmax) { vmax = v.b; }
    if (v.c > vmax) { vmax = v.c; }
    if (v.b < vmin) { vmin = v.b; }
    if (v.c < vmin) { vmin = v.c; }

    const float v0 = -0.5f * (vmax + vmin);
    const float inv_vbus = 1.0f / vbus;

    const float d[3] = {
        0.5f + (v.a + v0) * inv_vbus,
        0.5f + (v.b + v0) * inv_vbus,
        0.5f + (v.c + v0) * inv_vbus,
    };

    bool clipped = false;
    for (int i = 0; i < 3; i++) {
        float x = d[i];
        if (x < 0.0f) {
            x = 0.0f;
            clipped = true;
        } else if (x > 1.0f) {
            x = 1.0f;
            clipped = true;
        } else {
            /* within range */
        }
        duty[i] = x;
    }
    return clipped;
}

uint8_t svpwm_reconstruct_currents(const float i_meas[3], const float duty_prev[3],
                                   foc_abc_t *out)
{
    uint8_t worst = 0U;
    if (duty_prev[1] > duty_prev[worst]) { worst = 1U; }
    if (duty_prev[2] > duty_prev[worst]) { worst = 2U; }

    float i[3] = { i_meas[0], i_meas[1], i_meas[2] };
    switch (worst) {
    case 0U:  i[0] = -(i[1] + i[2]); break;
    case 1U:  i[1] = -(i[0] + i[2]); break;
    default:  i[2] = -(i[0] + i[1]); break;
    }

    out->a = i[0];
    out->b = i[1];
    out->c = i[2];
    return worst;
}
