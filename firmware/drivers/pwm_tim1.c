/**
 * @file pwm_tim1.c
 * @brief TIM1 motor-control PWM.
 */
#include "pwm_tim1.h"
#include "board.h"

static volatile bool s_break;

static uint32_t deadtime_dtg(uint32_t ns)
{
    /* tDTS = 1/170 MHz = 5.88 ns; DTG[7:5] = 0xx -> DT = DTG * tDTS (max 127). */
    uint32_t dtg = (ns * (SYSCLK_HZ / 1000000UL) + 999UL) / 1000UL;
    return (dtg > 127UL) ? 127UL : dtg;
}

void pwm_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_TIM1EN;
    (void)RCC->APB2ENR;

    /* Outputs low before handing the pins to the timer. */
    gpio_af(PWM_AH_PORT, PWM_AH_PIN, PWM_AF_H);
    gpio_af(PWM_BH_PORT, PWM_BH_PIN, PWM_AF_H);
    gpio_af(PWM_CH_PORT, PWM_CH_PIN, PWM_AF_H);
    gpio_af(PWM_AL_PORT, PWM_AL_PIN, PWM_AF_AL);
    gpio_af(PWM_BL_PORT, PWM_BL_PIN, PWM_AF_BL);
    gpio_af(PWM_CL_PORT, PWM_CL_PIN, PWM_AF_CL);

    TIM1->CR1 = 0U;
    TIM1->PSC = 0U;
    TIM1->ARR = PWM_ARR;
    TIM1->RCR = 0U;               /* update at peak and valley */
    TIM1->CR1 = TIM_CR1_CMS_0 | TIM_CR1_ARPE;   /* centre-aligned mode 1 */

    /* CH1-3: PWM mode 1 with preload. CH4: PWM mode 2 -> rising edge just
     * before the peak, used as ADC trigger. */
    TIM1->CCMR1 = (6UL << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC1PE |
                  (6UL << TIM_CCMR1_OC2M_Pos) | TIM_CCMR1_OC2PE;
    TIM1->CCMR2 = (6UL << TIM_CCMR2_OC3M_Pos) | TIM_CCMR2_OC3PE |
                  (7UL << TIM_CCMR2_OC4M_Pos) | TIM_CCMR2_OC4PE;
    TIM1->CCR1 = PWM_ARR / 2U;
    TIM1->CCR2 = PWM_ARR / 2U;
    TIM1->CCR3 = PWM_ARR / 2U;
    TIM1->CCR4 = PWM_ARR - 1U;

    /* TRGO2 = OC4REF (MMS2 = 0111). Idle states (OISx/OISxN) = 0: all low. */
    TIM1->CR2 = (7UL << TIM_CR2_MMS2_Pos);

    TIM1->CCER = TIM_CCER_CC1E | TIM_CCER_CC1NE |
                 TIM_CCER_CC2E | TIM_CCER_CC2NE |
                 TIM_CCER_CC3E | TIM_CCER_CC3NE;

    /* Break from COMP1/2/4 (over-current), active high, filtered. */
    TIM1->AF1 = TIM1_AF1_BKCMP1E | TIM1_AF1_BKCMP2E | TIM1_AF1_BKCMP4E;
    TIM1->BDTR = deadtime_dtg(PWM_DEADTIME_NS) |
                 TIM_BDTR_OSSR | TIM_BDTR_OSSI |
                 TIM_BDTR_BKE | TIM_BDTR_BKP |
                 (2UL << TIM_BDTR_BKF_Pos);          /* fCK_INT, N = 4 */

    TIM1->DIER = TIM_DIER_BIE;
    NVIC_SetPriority(TIM1_BRK_TIM15_IRQn, IRQ_PRIO_BREAK);
    NVIC_EnableIRQ(TIM1_BRK_TIM15_IRQn);

    TIM1->EGR = TIM_EGR_UG;
    TIM1->SR = 0U;
    TIM1->CR1 |= TIM_CR1_CEN;
}

void pwm_set_duty(const float duty[3])
{
    const float arr = (float)PWM_ARR;
    TIM1->CCR1 = (uint32_t)(duty[0] * arr);
    TIM1->CCR2 = (uint32_t)(duty[1] * arr);
    TIM1->CCR3 = (uint32_t)(duty[2] * arr);
}

bool pwm_enable(void)
{
    if (s_break || ((TIM1->SR & TIM_SR_BIF) != 0U)) {
        return false;
    }
    TIM1->BDTR |= TIM_BDTR_MOE;
    return true;
}

void pwm_disable(void)
{
    TIM1->BDTR &= ~TIM_BDTR_MOE;
}

bool pwm_is_enabled(void)
{
    return (TIM1->BDTR & TIM_BDTR_MOE) != 0U;
}

bool pwm_break_latched(void)
{
    return s_break;
}

void pwm_break_clear(void)
{
    TIM1->SR &= ~TIM_SR_BIF;
    s_break = false;
}

/* The bridge is already off (hardware). Latch for the fault manager. */
void TIM1_BRK_TIM15_IRQHandler(void)
{
    if ((TIM1->SR & TIM_SR_BIF) != 0U) {
        TIM1->SR &= ~TIM_SR_BIF;
        TIM1->BDTR &= ~TIM_BDTR_MOE;
        s_break = true;
    }
}
