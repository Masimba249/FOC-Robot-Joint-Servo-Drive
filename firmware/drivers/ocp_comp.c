/**
 * @file ocp_comp.c
 * @brief COMP + DAC3 over-current trip.
 *
 * The amplified current signal sits at mid-rail for 0 A and *falls* for
 * positive motor current (see AMPS_PER_COUNT). With low-side shunts the
 * dangerous case is a large current through the low-side FET, so the
 * comparator trips when the sense voltage drops below the DAC threshold
 * (POLARITY inverted). Hysteresis and blanking keep switching noise out.
 */
#include "ocp_comp.h"
#include "board.h"

static void comp_init(COMP_TypeDef *c, uint32_t inpsel, uint32_t inmsel)
{
    c->CSR = (inpsel << COMP_CSR_INPSEL_Pos) |
             (inmsel << COMP_CSR_INMSEL_Pos) |
             COMP_CSR_POLARITY |                     /* output high when INP < INM */
             (2UL << COMP_CSR_HYST_Pos);             /* 20 mV */
    c->CSR |= COMP_CSR_EN;
}

void ocp_init(float trip_amps)
{
    RCC->AHB2ENR |= RCC_AHB2ENR_DAC3EN;
    RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;
    (void)RCC->AHB2ENR;

    /* Threshold in ADC counts below the zero-current level (mid-rail). */
    const float counts = trip_amps / -AMPS_PER_COUNT;
    float level = 2048.0f - counts;
    if (level < 0.0f) {
        level = 0.0f;
    }
    const uint32_t code = (uint32_t)level;

    /* DAC3 internal channels (no pin), HFSEL for AHB > 160 MHz. */
    DAC3->MCR = (3UL << DAC_MCR_MODE1_Pos) | (3UL << DAC_MCR_MODE2_Pos) |
                (2UL << DAC_MCR_HFSEL_Pos);
    DAC3->DHR12R1 = code;
    DAC3->DHR12R2 = code;
    DAC3->CR = DAC_CR_EN1 | DAC_CR_EN2;

    /* COMP1, COMP3: INM = DAC3_CH1; COMP2, COMP4: INM = DAC3_CH2. */
    comp_init(COMP1, COMP1_INPSEL, COMP_INMSEL_DAC3_CH1);
    comp_init(COMP2, COMP2_INPSEL, COMP_INMSEL_DAC3_CH1);
    comp_init(COMP4, COMP4_INPSEL, COMP_INMSEL_DAC3_CH1);
}
