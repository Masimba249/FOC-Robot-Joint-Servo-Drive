/**
 * @file adc_isense.c
 * @brief OPAMP + ADC current sensing for the STM32G474.
 */
#include "adc_isense.h"
#include "board.h"

static float s_offset[3] = { 2048.0f, 2048.0f, 2048.0f };

static void delay_cycles(uint32_t n)
{
    for (volatile uint32_t i = 0U; i < n; i++) {
    }
}

static void opamp_pga_init(OPAMP_TypeDef *op)
{
    /* PGA, non-inverting gain 32 (PGGAIN = 00100), VINP0, output routed to
     * the ADC internally, high-speed mode. */
    op->CSR = (0UL << OPAMP_CSR_VPSEL_Pos) |
              (2UL << OPAMP_CSR_VMSEL_Pos) |          /* PGA mode */
              (4UL << OPAMP_CSR_PGGAIN_Pos) |
              OPAMP_CSR_OPAMPINTEN | OPAMP_CSR_HIGHSPEEDEN;
    op->CSR |= OPAMP_CSR_OPAMPxEN;
}

static void adc_enable(ADC_TypeDef *adc)
{
    adc->CR &= ~ADC_CR_DEEPPWD;
    adc->CR |= ADC_CR_ADVREGEN;
    delay_cycles(170U * 25U);                 /* tADCVREG_STUP = 20 us */
    adc->CR &= ~ADC_CR_ADCALDIF;              /* single-ended calibration */
    adc->CR |= ADC_CR_ADCAL;
    while ((adc->CR & ADC_CR_ADCAL) != 0U) {
    }
    delay_cycles(100U);
    adc->ISR = ADC_ISR_ADRDY;
    adc->CR |= ADC_CR_ADEN;
    while ((adc->ISR & ADC_ISR_ADRDY) == 0U) {
    }
}

static void set_smp(ADC_TypeDef *adc, uint32_t ch, uint32_t smp)
{
    if (ch < 10U) {
        adc->SMPR1 = (adc->SMPR1 & ~(7UL << (ch * 3U))) | (smp << (ch * 3U));
    } else {
        const uint32_t s = (ch - 10U) * 3U;
        adc->SMPR2 = (adc->SMPR2 & ~(7UL << s)) | (smp << s);
    }
}

void adc_isense_init(void)
{
    RCC->AHB2ENR |= RCC_AHB2ENR_ADC12EN;
    RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;     /* OPAMP registers live in SYSCFG space */
    (void)RCC->AHB2ENR;

    gpio_mode(ISENSE_A_PORT, ISENSE_A_PIN, 3U);
    gpio_mode(ISENSE_B_PORT, ISENSE_B_PIN, 3U);
    gpio_mode(ISENSE_C_PORT, ISENSE_C_PIN, 3U);
    gpio_mode(VBUS_PORT, VBUS_PIN, 3U);
    gpio_mode(NTC_PORT, NTC_PIN, 3U);

    opamp_pga_init(OPAMP1);
    opamp_pga_init(OPAMP2);
    opamp_pga_init(OPAMP3);

    /* ADC clock = HCLK/4 = 42.5 MHz (synchronous, no jitter vs. TIM1);
     * dual mode: injected simultaneous only. */
    ADC12_COMMON->CCR = (3UL << ADC_CCR_CKMODE_Pos) | (5UL << ADC_CCR_DUAL_Pos);

    adc_enable(ADC1);
    adc_enable(ADC2);

    /* Sample times: 6.5 cycles for OPAMP outputs, 47.5 for the dividers. */
    set_smp(ADC1, ADC1_CH_OPAMP1, 1U);
    set_smp(ADC2, ADC2_CH_OPAMP2, 1U);
    set_smp(ADC2, ADC2_CH_OPAMP3, 1U);
    set_smp(ADC1, ADC1_CH_VBUS, 4U);
    set_smp(ADC1, ADC1_CH_NTC, 4U);

    const uint32_t trig = (ADC_JEXTSEL_TIM1_TRGO2 << ADC_JSQR_JEXTSEL_Pos) |
                          (1UL << ADC_JSQR_JEXTEN_Pos);           /* rising edge */
    ADC1->JSQR = trig | (1UL << ADC_JSQR_JL_Pos) |
                 (ADC1_CH_OPAMP1 << ADC_JSQR_JSQ1_Pos) | (ADC1_CH_VBUS << ADC_JSQR_JSQ2_Pos);
    ADC2->JSQR = trig | (1UL << ADC_JSQR_JL_Pos) |
                 (ADC2_CH_OPAMP2 << ADC_JSQR_JSQ1_Pos) | (ADC2_CH_OPAMP3 << ADC_JSQR_JSQ2_Pos);

    /* Regular group (ADC1): one conversion of the NTC, software start. */
    ADC1->SQR1 = (0UL << ADC_SQR1_L_Pos) | (ADC1_CH_NTC << ADC_SQR1_SQ1_Pos);

    ADC1->CR |= ADC_CR_JADSTART;              /* arm: wait for TIM1 triggers */
}

void adc_isense_start(void)
{
    ADC1->ISR = ADC_ISR_JEOS;
    ADC1->IER |= ADC_IER_JEOSIE;
    NVIC_SetPriority(ADC1_2_IRQn, IRQ_PRIO_CONTROL);
    NVIC_EnableIRQ(ADC1_2_IRQn);
}

void adc_isense_calibrate_offsets(uint32_t n)
{
    float acc[3] = { 0.0f, 0.0f, 0.0f };
    for (uint32_t k = 0U; k < n; k++) {
        ADC1->ISR = ADC_ISR_JEOS;
        while ((ADC1->ISR & ADC_ISR_JEOS) == 0U) {
        }
        acc[0] += (float)ADC1->JDR1;
        acc[1] += (float)ADC2->JDR1;
        acc[2] += (float)ADC2->JDR2;
    }
    for (int i = 0; i < 3; i++) {
        s_offset[i] = acc[i] / (float)n;
    }
}

void adc_isense_read(adc_sample_t *s)
{
    ADC1->ISR = ADC_ISR_JEOS;
    s->i_abc[0] = ((float)ADC1->JDR1 - s_offset[0]) * AMPS_PER_COUNT;
    s->i_abc[1] = ((float)ADC2->JDR1 - s_offset[1]) * AMPS_PER_COUNT;
    s->i_abc[2] = ((float)ADC2->JDR2 - s_offset[2]) * AMPS_PER_COUNT;
    s->vbus = (float)ADC1->JDR2 * VBUS_PER_COUNT;
}

uint16_t adc_read_ntc_raw(void)
{
    ADC1->ISR = ADC_ISR_EOC;
    ADC1->CR |= ADC_CR_ADSTART;
    uint32_t guard = 100000U;
    while (((ADC1->ISR & ADC_ISR_EOC) == 0U) && (guard > 0U)) {
        guard--;
    }
    return (uint16_t)ADC1->DR;
}
