/**
 * @file board.h
 * @brief Pin map and analogue scaling for the FOC servo drive (rev A).
 *
 * The same firmware runs on the NUCLEO-G474RE + X-NUCLEO-IHM08M1 dev kit
 * and on the custom board; only this file changes. Alternate-function
 * numbers are from DS12288 (STM32G474xB/xC/xE) table 13 - re-check them
 * against the datasheet when the pinout changes.
 */
#ifndef BOARD_H
#define BOARD_H

#include "stm32g4xx.h"

/* ---------------------------------------------------------------- clocks */
#define SYSCLK_HZ          170000000UL
#define PWM_FREQ_HZ        20000UL
#define PWM_ARR            (SYSCLK_HZ / (2UL * PWM_FREQ_HZ))     /* 4250, centre-aligned */
#define PWM_DEADTIME_NS    100UL                                 /* extra MCU dead time */
#define CONTROL_TS         (1.0f / (float)PWM_FREQ_HZ)

/* ------------------------------------------------------- TIM1 PWM outputs */
#define PWM_AH_PORT GPIOA
#define PWM_AH_PIN  8U     /* TIM1_CH1  AF6 */
#define PWM_BH_PORT GPIOA
#define PWM_BH_PIN  9U     /* TIM1_CH2  AF6 */
#define PWM_CH_PORT GPIOA
#define PWM_CH_PIN  10U    /* TIM1_CH3  AF6 */
#define PWM_AL_PORT GPIOB
#define PWM_AL_PIN  13U    /* TIM1_CH1N AF6 */
#define PWM_BL_PORT GPIOB
#define PWM_BL_PIN  14U    /* TIM1_CH2N AF6 */
#define PWM_CL_PORT GPIOB
#define PWM_CL_PIN  15U    /* TIM1_CH3N AF4 */
#define PWM_AF_H    6U
#define PWM_AF_AL   6U
#define PWM_AF_BL   6U
#define PWM_AF_CL   4U

/* ---------------------------------------------- current sensing (OPAMP) */
#define ISENSE_A_PORT GPIOA
#define ISENSE_A_PIN  1U   /* OPAMP1_VINP (VINP0) */
#define ISENSE_B_PORT GPIOA
#define ISENSE_B_PIN  7U   /* OPAMP2_VINP (VINP0) */
#define ISENSE_C_PORT GPIOB
#define ISENSE_C_PIN  0U   /* OPAMP3_VINP (VINP0) */

#define ADC1_CH_OPAMP1  13U   /* VOPAMP1 internal */
#define ADC2_CH_OPAMP2  16U   /* VOPAMP2 internal */
#define ADC2_CH_OPAMP3  18U   /* VOPAMP3 internal */

#define R_SHUNT_OHM      0.002f
#define PGA_GAIN         32.0f    /* OPAMP PGA, non-inverting */
#define ISENSE_BIAS_ATTEN 0.5f    /* bias network halves the shunt voltage */
#define ADC_VREF         3.3f
#define ADC_FULL_SCALE   4096.0f
/* Positive current flows into the motor, i.e. out of the shunt top: the
 * sense voltage falls, hence the minus sign. */
#define AMPS_PER_COUNT   (-(ADC_VREF / ADC_FULL_SCALE) / (R_SHUNT_OHM * PGA_GAIN * ISENSE_BIAS_ATTEN))

/* ----------------------------------------- bus voltage and temperature */
#define VBUS_PORT    GPIOA
#define VBUS_PIN     0U    /* ADC1_IN1 */
#define ADC1_CH_VBUS 1U
#define VBUS_DIVIDER 19.0f /* 180k / 10k */
#define VBUS_PER_COUNT ((ADC_VREF / ADC_FULL_SCALE) * VBUS_DIVIDER)

#define NTC_PORT     GPIOB
#define NTC_PIN      1U    /* ADC1_IN12 */
#define ADC1_CH_NTC  12U
#define NTC_R25      10000.0f
#define NTC_BETA     3435.0f
#define NTC_RPULLUP  10000.0f

/* ADC injected trigger: TIM1_TRGO2 (RM0440 table "ADC1/2 external triggers
 * for injected channels", JEXTSEL = 8). */
#define ADC_JEXTSEL_TIM1_TRGO2 8U

/* -------------------------------------------- hardware over-current trip */
/* COMP1/2/4 compare the amplified phase currents (OPAMP VOUT pins routed to
 * the comparator inputs on the PCB) with DAC3 thresholds. */
#define OCP_TRIP_AMPS    35.0f
#define COMP1_INPSEL     0U    /* INP0 */
#define COMP2_INPSEL     0U
#define COMP4_INPSEL     0U
#define COMP_INMSEL_DAC3_CH1 4U   /* COMP1/COMP3: DAC3_CH1; COMP2/COMP4: DAC3_CH2 */

/* -------------------------------------------------- encoder (AS5047P) */
#define ENC_SPI          SPI1
#define ENC_SCK_PORT GPIOA
#define ENC_SCK_PIN  5U    /* AF5 */
#define ENC_MISO_PORT GPIOA
#define ENC_MISO_PIN 6U    /* AF5 */
#define ENC_MOSI_PORT GPIOB
#define ENC_MOSI_PIN 5U    /* AF5 */
#define ENC_CS_PORT  GPIOA
#define ENC_CS_PIN   4U    /* GPIO */
#define ENC_SPI_AF   5U
#define ENC_SPI_BR   4U    /* fPCLK2 / 32 = 5.3 MHz (AS5047P max 10 MHz) */

/* ---------------------------------------------- gate driver (DRV8353RS) */
#define DRV_SPI      SPI3
#define DRV_SCK_PORT GPIOC
#define DRV_SCK_PIN  10U   /* AF6 */
#define DRV_MISO_PORT GPIOC
#define DRV_MISO_PIN 11U   /* AF6 */
#define DRV_MOSI_PORT GPIOC
#define DRV_MOSI_PIN 12U   /* AF6 */
#define DRV_CS_PORT  GPIOA
#define DRV_CS_PIN   15U
#define DRV_SPI_AF   6U
#define DRV_EN_PORT  GPIOB
#define DRV_EN_PIN   12U
#define DRV_NFAULT_PORT GPIOC
#define DRV_NFAULT_PIN  3U

/* ------------------------------------------------------------- FDCAN1 */
#define CAN_RX_PORT GPIOA
#define CAN_RX_PIN  11U    /* AF9 */
#define CAN_TX_PORT GPIOA
#define CAN_TX_PIN  12U    /* AF9 */
#define CAN_AF      9U
#define CAN_STBY_PORT GPIOB
#define CAN_STBY_PIN  4U   /* TCAN1042 STB, low = normal */

/* --------------------------------------------------------------- misc */
#define LED_PORT     GPIOB
#define LED_PIN      2U    /* status LED (PA5/LD2 on the Nucleo is used as encoder SCK) */
#define LIMIT_NEG_PORT GPIOC
#define LIMIT_NEG_PIN  0U
#define LIMIT_POS_PORT GPIOC
#define LIMIT_POS_PIN  1U
#define BOOT_PIN_PORT  GPIOC
#define BOOT_PIN_PIN   13U  /* user button on the Nucleo: hold at reset -> bootloader */

/* Interrupt priorities (NVIC, 4 bits). 0..4 are above FreeRTOS's
 * configMAX_SYSCALL_INTERRUPT_PRIORITY and may not call the RTOS API. */
#define IRQ_PRIO_CONTROL  0U   /* ADC JEOS: current loop */
#define IRQ_PRIO_BREAK    0U   /* TIM1 break */
#define IRQ_PRIO_CAN      5U   /* FDCAN RX -> queue (FromISR API) */
#define IRQ_PRIO_FAULTPIN 6U

/* ---------------------------------------------------------- helpers */
static inline void gpio_mode(GPIO_TypeDef *port, uint32_t pin, uint32_t mode)
{
    port->MODER = (port->MODER & ~(3UL << (pin * 2U))) | (mode << (pin * 2U));
}

static inline void gpio_af(GPIO_TypeDef *port, uint32_t pin, uint32_t af)
{
    volatile uint32_t *afr = &port->AFR[pin >> 3];
    const uint32_t sh = (pin & 7U) * 4U;
    *afr = (*afr & ~(0xFUL << sh)) | (af << sh);
    gpio_mode(port, pin, 2U);
    port->OSPEEDR |= (3UL << (pin * 2U));
}

static inline void gpio_set(GPIO_TypeDef *port, uint32_t pin, int on)
{
    port->BSRR = on ? (1UL << pin) : (1UL << (pin + 16U));
}

static inline int gpio_get(const GPIO_TypeDef *port, uint32_t pin)
{
    return (int)((port->IDR >> pin) & 1UL);
}

/** 170 MHz from HSI16 via the PLL, boost mode, 4 flash wait states. */
void board_clock_init(void);

/** Enable GPIO clocks and configure LED, limit switches, boot pin, CAN STBY. */
void board_gpio_init(void);

/** Millisecond tick (FreeRTOS tick in the application, SysTick in the bootloader). */
uint32_t board_millis(void);

#endif /* BOARD_H */
