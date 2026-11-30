/**
 * @file cordic.c
 * @brief CORDIC co-processor in cosine mode, two results (cos, sin).
 */
#include "cordic.h"
#include "board.h"

#define Q31_SCALE 2147483648.0f

void cordic_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_CORDICEN;
    (void)RCC->AHB1ENR;
    /* FUNC = cosine (0), PRECISION = 6 (24 iterations, ~2^-19), SCALE = 0,
     * NRES = 2 (cos then sin), NARGS = 1 (modulus defaults to 1), q1.31. */
    CORDIC->CSR = (0UL << CORDIC_CSR_FUNC_Pos) | (6UL << CORDIC_CSR_PRECISION_Pos) |
                  CORDIC_CSR_NRES;
}

void cordic_sincos(float theta, foc_sincos_t *out)
{
    /* Argument is angle / pi in q1.31, range [-1, 1). */
    const float x = foc_wrap_pi(theta) * (1.0f / FOC_PI);
    int32_t arg = (int32_t)(x * Q31_SCALE);
    CORDIC->WDATA = (uint32_t)arg;
    const int32_t c = (int32_t)CORDIC->RDATA;   /* read stalls until ready */
    const int32_t s = (int32_t)CORDIC->RDATA;
    out->c = (float)c * (1.0f / Q31_SCALE);
    out->s = (float)s * (1.0f / Q31_SCALE);
}
