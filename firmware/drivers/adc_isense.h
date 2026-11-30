/**
 * @file adc_isense.h
 * @brief Phase-current sensing (OPAMP PGA + ADC1/ADC2 injected, dual
 *        simultaneous), bus voltage, and NTC temperature.
 *
 * ADC1 injected: [OPAMP1 (ia), VBUS]   ADC2 injected: [OPAMP2 (ib), OPAMP3 (ic)]
 * Both start on TIM1_TRGO2 (counter peak). The JEOS interrupt of ADC1 runs
 * the 20 kHz control loop (see main.c: ADC1_2_IRQHandler).
 */
#ifndef ADC_ISENSE_H
#define ADC_ISENSE_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float i_abc[3];   /**< Offset-corrected phase currents [A]. */
    float vbus;       /**< [V]. */
} adc_sample_t;

void adc_isense_init(void);

/** Enable the injected-conversion interrupt (start of the control loop). */
void adc_isense_start(void);

/**
 * Average the zero-current readings with the bridge off. Call before the
 * control loop starts; blocks for n PWM periods.
 */
void adc_isense_calibrate_offsets(uint32_t n);

/** Read and scale the latest injected results; clears the JEOS flag. */
void adc_isense_read(adc_sample_t *s);

/** Software-triggered regular conversion of the NTC channel (raw counts). */
uint16_t adc_read_ntc_raw(void);

#endif /* ADC_ISENSE_H */
