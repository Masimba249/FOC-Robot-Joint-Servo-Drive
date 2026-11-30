/**
 * @file foc_math.h
 * @brief Basic types and transforms for field-oriented control.
 *
 * Pure C11, no hardware dependencies. All angles are in radians, all
 * quantities in SI units (A, V, rad/s) unless stated otherwise.
 */
#ifndef FOC_MATH_H
#define FOC_MATH_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define FOC_PI          3.14159265358979323846f
#define FOC_TWO_PI      6.28318530717958647692f
#define FOC_SQRT3       1.73205080756887729353f
#define FOC_INV_SQRT3   0.57735026918962576451f
#define FOC_TWO_BY_SQRT3 1.15470053837925152902f

/** Three-phase quantity. */
typedef struct {
    float a;
    float b;
    float c;
} foc_abc_t;

/** Stationary two-axis quantity. */
typedef struct {
    float alpha;
    float beta;
} foc_ab_t;

/** Rotating two-axis quantity. */
typedef struct {
    float d;
    float q;
} foc_dq_t;

/** Pre-computed sine/cosine of an angle. */
typedef struct {
    float s;
    float c;
} foc_sincos_t;

/** Signature of a sin/cos provider (software or CORDIC). */
typedef void (*foc_sincos_fn)(float theta, foc_sincos_t *out);

static inline float foc_clampf(float x, float lo, float hi)
{
    return (x < lo) ? lo : ((x > hi) ? hi : x);
}

static inline float foc_absf(float x)
{
    return (x < 0.0f) ? -x : x;
}

static inline float foc_signf(float x)
{
    return (x > 0.0f) ? 1.0f : ((x < 0.0f) ? -1.0f : 0.0f);
}

/** Wrap an angle to [-pi, pi). */
float foc_wrap_pi(float x);

/** Wrap an angle to [0, 2*pi). */
float foc_wrap_2pi(float x);

/** Software sin/cos (libm). Default provider. */
void foc_sincos_soft(float theta, foc_sincos_t *out);

/** Install a sin/cos provider (e.g. the STM32G4 CORDIC). NULL restores default. */
void foc_set_sincos_provider(foc_sincos_fn fn);

/** Compute sin/cos through the installed provider. */
void foc_sincos(float theta, foc_sincos_t *out);

/** Clarke transform using all three phase currents (amplitude-invariant). */
void foc_clarke3(const foc_abc_t *in, foc_ab_t *out);

/** Clarke transform from phases a and b only (assumes a + b + c = 0). */
void foc_clarke2(float ia, float ib, foc_ab_t *out);

/** Park transform: stationary -> rotating frame. */
void foc_park(const foc_ab_t *in, const foc_sincos_t *sc, foc_dq_t *out);

/** Inverse Park transform: rotating -> stationary frame. */
void foc_inv_park(const foc_dq_t *in, const foc_sincos_t *sc, foc_ab_t *out);

/** Inverse Clarke transform: stationary -> three phase. */
void foc_inv_clarke(const foc_ab_t *in, foc_abc_t *out);

/** First-order low-pass filter state. */
typedef struct {
    float alpha;   /**< Smoothing factor, 0 < alpha <= 1. */
    float y;       /**< Filter output. */
} foc_lpf_t;

/** Initialise a first-order LPF from cut-off frequency and sample time. */
void foc_lpf_init(foc_lpf_t *f, float cutoff_hz, float ts);

static inline float foc_lpf_step(foc_lpf_t *f, float x)
{
    f->y += f->alpha * (x - f->y);
    return f->y;
}

#ifdef __cplusplus
}
#endif

#endif /* FOC_MATH_H */
