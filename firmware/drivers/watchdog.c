/**
 * @file watchdog.c
 * @brief IWDG driver.
 */
#include "watchdog.h"
#include "board.h"

void watchdog_init(uint32_t timeout_ms)
{
    /* LSI 32 kHz / 256 = 125 Hz -> 8 ms per count, reload <= 4095. */
    uint32_t reload = timeout_ms / 8U;
    if (reload > 4095U) {
        reload = 4095U;
    }
    if (reload == 0U) {
        reload = 1U;
    }
    IWDG->KR = 0xCCCCU;            /* start */
    IWDG->KR = 0x5555U;            /* unlock PR/RLR */
    IWDG->PR = 6U;                 /* /256 */
    IWDG->RLR = reload;
    while (IWDG->SR != 0U) {
    }
    IWDG->KR = 0xAAAAU;
}

void watchdog_kick(void)
{
    IWDG->KR = 0xAAAAU;
}
