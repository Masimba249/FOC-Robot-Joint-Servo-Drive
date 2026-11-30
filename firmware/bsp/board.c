/**
 * @file board.c
 * @brief Clock tree and basic GPIO for the STM32G474RE.
 */
#include "board.h"

void board_clock_init(void)
{
    /* Boost mode (Range 1, R1MODE = 0) is required above 150 MHz. */
    RCC->APB1ENR1 |= RCC_APB1ENR1_PWREN;
    (void)RCC->APB1ENR1;
    PWR->CR5 &= ~PWR_CR5_R1MODE;

    FLASH->ACR = (FLASH->ACR & ~FLASH_ACR_LATENCY) | FLASH_ACR_LATENCY_4WS |
                 FLASH_ACR_PRFTEN | FLASH_ACR_ICEN | FLASH_ACR_DCEN;
    while ((FLASH->ACR & FLASH_ACR_LATENCY) != FLASH_ACR_LATENCY_4WS) {
    }

    RCC->CR |= RCC_CR_HSION;
    while ((RCC->CR & RCC_CR_HSIRDY) == 0U) {
    }

    /* HSI16 / 4 * 85 / 2 = 170 MHz */
    RCC->CR &= ~RCC_CR_PLLON;
    while ((RCC->CR & RCC_CR_PLLRDY) != 0U) {
    }
    RCC->PLLCFGR = RCC_PLLCFGR_PLLSRC_HSI |
                   (3UL << RCC_PLLCFGR_PLLM_Pos) |      /* /4 */
                   (85UL << RCC_PLLCFGR_PLLN_Pos) |     /* x85 */
                   (0UL << RCC_PLLCFGR_PLLR_Pos) |      /* /2 */
                   RCC_PLLCFGR_PLLREN;
    RCC->CR |= RCC_CR_PLLON;
    while ((RCC->CR & RCC_CR_PLLRDY) == 0U) {
    }

    /* Switch via AHB/2 to avoid a current step (RM0440 6.1.5). */
    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_HPRE) | RCC_CFGR_HPRE_DIV2;
    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW) | RCC_CFGR_SW_PLL;
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) {
    }
    for (volatile uint32_t i = 0U; i < 200U; i++) {
        /* > 1 us at 85 MHz */
    }
    RCC->CFGR = (RCC->CFGR & ~(RCC_CFGR_HPRE | RCC_CFGR_PPRE1 | RCC_CFGR_PPRE2));

    /* FDCAN kernel clock = PCLK1 (170 MHz). */
    RCC->CCIPR = (RCC->CCIPR & ~RCC_CCIPR_FDCANSEL) | (2UL << RCC_CCIPR_FDCANSEL_Pos);

    SystemCoreClock = SYSCLK_HZ;
}

void board_gpio_init(void)
{
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOAEN | RCC_AHB2ENR_GPIOBEN | RCC_AHB2ENR_GPIOCEN;
    (void)RCC->AHB2ENR;

    gpio_mode(LED_PORT, LED_PIN, 1U);
    gpio_set(LED_PORT, LED_PIN, 0);

    /* Limit switches and boot pin: inputs with pull-up (switches to GND). */
    gpio_mode(LIMIT_NEG_PORT, LIMIT_NEG_PIN, 0U);
    gpio_mode(LIMIT_POS_PORT, LIMIT_POS_PIN, 0U);
    LIMIT_NEG_PORT->PUPDR |= (1UL << (LIMIT_NEG_PIN * 2U));
    LIMIT_POS_PORT->PUPDR |= (1UL << (LIMIT_POS_PIN * 2U));
    gpio_mode(BOOT_PIN_PORT, BOOT_PIN_PIN, 0U);

    /* CAN transceiver out of standby. */
    gpio_mode(CAN_STBY_PORT, CAN_STBY_PIN, 1U);
    gpio_set(CAN_STBY_PORT, CAN_STBY_PIN, 0);
}
