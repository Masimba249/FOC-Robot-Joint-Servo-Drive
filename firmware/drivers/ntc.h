/**
 * @file ntc.h
 * @brief NTC thermistor conversion (beta equation). Pure, unit-tested.
 *
 * Circuit: VREF -- R_pullup -- ADC -- NTC -- GND.
 */
#ifndef NTC_H
#define NTC_H

#include <math.h>
#include <stdint.h>

/**
 * @param raw        ADC counts (0..full_scale-1).
 * @param full_scale 4096 for 12-bit.
 * @return temperature in degC (clamped to -40..200).
 */
static inline float ntc_to_celsius(uint16_t raw, float full_scale, float r25,
                                   float beta, float r_pullup)
{
    float ratio = (float)raw / full_scale;
    if (ratio < 1e-4f) {
        return 200.0f;                       /* short to GND: treat as hot */
    }
    if (ratio > 0.9999f) {
        return -40.0f;                       /* open: treat as cold, flagged elsewhere */
    }
    const float r = r_pullup * ratio / (1.0f - ratio);
    const float inv_t = (1.0f / 298.15f) + logf(r / r25) / beta;
    float t = (1.0f / inv_t) - 273.15f;
    if (t < -40.0f) {
        t = -40.0f;
    }
    if (t > 200.0f) {
        t = 200.0f;
    }
    return t;
}

#endif /* NTC_H */
