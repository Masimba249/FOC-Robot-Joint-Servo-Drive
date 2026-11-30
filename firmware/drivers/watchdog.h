/**
 * @file watchdog.h
 * @brief Independent watchdog (IWDG, LSI 32 kHz).
 */
#ifndef WATCHDOG_H
#define WATCHDOG_H

#include <stdint.h>

/** Start the IWDG with a timeout in milliseconds (max ~32 s). */
void watchdog_init(uint32_t timeout_ms);

void watchdog_kick(void);

#endif /* WATCHDOG_H */
