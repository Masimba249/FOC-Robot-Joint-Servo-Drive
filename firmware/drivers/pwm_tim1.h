/**
 * @file pwm_tim1.h
 * @brief TIM1 centre-aligned 3-phase PWM with break input and ADC trigger.
 *
 *  - 20 kHz centre-aligned (mode 1), complementary outputs, dead time.
 *  - OC4REF -> TRGO2 triggers the ADC injected conversions at the counter
 *    peak, where all low-side FETs conduct.
 *  - COMP1/2/4 drive the break input: outputs go to their idle (all FETs off)
 *    level in hardware, without software, in well under 1 us.
 *  - Clearing MOE is the software "all FETs off" path.
 */
#ifndef PWM_TIM1_H
#define PWM_TIM1_H

#include <stdbool.h>
#include <stdint.h>

void pwm_init(void);

/** Write duties (0..1) for phases a, b, c. Take effect at the next update. */
void pwm_set_duty(const float duty[3]);

/** Enable the outputs (set MOE). Refused while the break flag is latched. */
bool pwm_enable(void);

/** All FETs off immediately (clear MOE). Safe to call from any context. */
void pwm_disable(void);

bool pwm_is_enabled(void);

/** True if the hardware break (over-current) fired since the last clear. */
bool pwm_break_latched(void);

/** Clear the latched break (fault reset). */
void pwm_break_clear(void);

#endif /* PWM_TIM1_H */
