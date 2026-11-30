/**
 * @file encoder_as5047p.h
 * @brief AS5047P 14-bit magnetic encoder on SPI1, read once per PWM period.
 *
 * A transfer is started at the end of each control ISR and runs in the
 * background (one 16-bit frame sits in the SPI FIFO, so no DMA is needed).
 * The next ISR collects the result. The AS5047P answers each frame with the
 * data requested by the previous one, so continuously requesting ANGLECOM
 * yields an angle that is one period (50 us) old; the PLL observer runs on
 * these samples.
 */
#ifndef ENCODER_AS5047P_H
#define ENCODER_AS5047P_H

#include <stdbool.h>
#include <stdint.h>

void encoder_init(void);

/** Start the next read (end of ISR). */
void encoder_start(void);

/**
 * Collect the previous transfer (start of ISR).
 * @param raw Angle 0..16383.
 * @return false on parity error, error flag or SPI not finished.
 */
bool encoder_collect(uint16_t *raw);

#endif /* ENCODER_AS5047P_H */
