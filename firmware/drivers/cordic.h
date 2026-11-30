/**
 * @file cordic.h
 * @brief STM32G4 CORDIC sin/cos (q1.31, 6 iterations, ~0.2 us).
 *
 * Installed as the control layer's sin/cos provider with
 * foc_set_sincos_provider(cordic_sincos).
 */
#ifndef CORDIC_H
#define CORDIC_H

#include "foc_math.h"

void cordic_init(void);
void cordic_sincos(float theta, foc_sincos_t *out);

#endif /* CORDIC_H */
