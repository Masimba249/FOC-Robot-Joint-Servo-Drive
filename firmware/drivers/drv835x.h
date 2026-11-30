/**
 * @file drv835x.h
 * @brief TI DRV8353RS smart gate driver over SPI3.
 *
 * SPI frame: bit15 W0 (1 = read) | bits14:11 address | bits10:0 data.
 * The frame helpers are pure and unit-tested; the rest talks to SPI3.
 */
#ifndef DRV835X_H
#define DRV835X_H

#include <stdbool.h>
#include <stdint.h>

#define DRV_REG_FAULT1     0x0U
#define DRV_REG_VGS2       0x1U
#define DRV_REG_DRV_CTRL   0x2U
#define DRV_REG_GATE_HS    0x3U
#define DRV_REG_GATE_LS    0x4U
#define DRV_REG_OCP_CTRL   0x5U
#define DRV_REG_CSA_CTRL   0x6U

/* Fault status 1 bits */
#define DRV_FAULT1_FAULT   (1U << 10)
#define DRV_FAULT1_VDS_OCP (1U << 9)
#define DRV_FAULT1_GDF     (1U << 8)
#define DRV_FAULT1_UVLO    (1U << 7)
#define DRV_FAULT1_OTSD    (1U << 6)

static inline uint16_t drv_frame(bool read, uint8_t addr, uint16_t data)
{
    return (uint16_t)((read ? 0x8000U : 0U) | ((uint16_t)(addr & 0xFU) << 11) | (data & 0x7FFU));
}

static inline uint16_t drv_data(uint16_t frame)
{
    return (uint16_t)(frame & 0x7FFU);
}

/** Configuration written at start-up (and checked by read-back). */
typedef struct {
    uint16_t drv_ctrl;   /* 6x PWM mode, OTW reporting */
    uint16_t gate_hs;    /* IDRIVEP/N high side, unlock */
    uint16_t gate_ls;    /* TDRIVE, IDRIVEP/N low side, CBC */
    uint16_t ocp_ctrl;   /* dead time, OCP mode, deglitch, VDS level */
    uint16_t csa_ctrl;   /* CSA unused (MCU op-amps), keep defaults */
} drv_config_t;

/** Default configuration (pure, so it is unit-testable on the PC). */
static inline void drv_default_config(drv_config_t *cfg)
{
    cfg->drv_ctrl = (0U << 5);                         /* PWM_MODE = 6x */
    /* LOCK = 011 (unlock), IDRIVEP_HS = 0x6, IDRIVEN_HS = 0x8. Tune the gate
     * currents for the FET gate charge and the desired slew rate. */
    cfg->gate_hs = (uint16_t)((3U << 8) | (0x6U << 4) | 0x8U);
    /* CBC = 1, TDRIVE = 4000 ns, IDRIVEP_LS = 0x6, IDRIVEN_LS = 0x8 */
    cfg->gate_ls = (uint16_t)((1U << 10) | (3U << 8) | (0x6U << 4) | 0x8U);
    /* TRETRY 4 ms, DEAD_TIME 100 ns, OCP_MODE latched, OCP_DEG 4 us, VDS_LVL 0.6 V */
    cfg->ocp_ctrl = (uint16_t)((0U << 10) | (1U << 8) | (1U << 6) | (2U << 4) | 0x9U);
    cfg->csa_ctrl = 0x283U;                            /* reset default */
}

void drv_init(void);

/** Write the configuration and verify it. Returns false on SPI mismatch. */
bool drv_configure(const drv_config_t *cfg);

/** Drive ENABLE. */
void drv_enable(bool on);

/** Read fault status 1 (11 bits). */
uint16_t drv_read_fault(void);

/** nFAULT pin asserted (active low). */
bool drv_fault_pin(void);

#endif /* DRV835X_H */
