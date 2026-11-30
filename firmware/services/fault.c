/**
 * @file fault.c
 * @brief Fault manager and protection checks.
 */
#include "fault.h"

void fault_init(fault_mgr_t *fm)
{
    fm->active = 0U;
    fm->pending = 0U;
    fm->condition = 0U;
    fm->last_code = 0U;
}

void fault_raise(fault_mgr_t *fm, fault_id_t id)
{
    const uint32_t bit = FAULT_BIT(id);
    if ((fm->active & bit) == 0U) {
        fm->active |= bit;
        fm->pending |= bit;
        fm->last_code = fault_error_code(id);
    }
}

void fault_set_condition(fault_mgr_t *fm, fault_id_t id, bool present)
{
    const uint32_t bit = FAULT_BIT(id);
    if (present) {
        fm->condition |= bit;
        fault_raise(fm, id);
    } else {
        fm->condition &= ~bit;
    }
}

bool fault_reset(fault_mgr_t *fm)
{
    fm->active &= fm->condition;
    fm->pending &= fm->active;
    if (fm->active == 0U) {
        fm->last_code = 0U;
    }
    return fm->active == 0U;
}

bool fault_pop_pending(fault_mgr_t *fm, fault_id_t *id)
{
    for (uint32_t i = 0U; i < (uint32_t)FAULT_COUNT; i++) {
        if ((fm->pending & (1UL << i)) != 0U) {
            fm->pending &= ~(1UL << i);
            *id = (fault_id_t)i;
            return true;
        }
    }
    return false;
}

uint16_t fault_error_code(fault_id_t id)
{
    switch (id) {
    case FAULT_OVERCURRENT_HW:  return 0x2311U; /* continuous over-current (device input) */
    case FAULT_OVERCURRENT_SW:  return 0x2320U; /* short circuit / earth leakage, device output */
    case FAULT_OVERVOLTAGE:     return 0x3210U; /* DC link over-voltage */
    case FAULT_UNDERVOLTAGE:    return 0x3220U; /* DC link under-voltage */
    case FAULT_OVERTEMP:        return 0x4310U; /* excess temperature drive */
    case FAULT_I2T:             return 0x2350U; /* load level fault (I2t, thermal state) */
    case FAULT_ENCODER:         return 0x7305U; /* incremental sensor 1 fault */
    case FAULT_COMMS_TIMEOUT:   return 0x8130U; /* life guard / heartbeat error */
    case FAULT_GATE_DRIVER:     return 0x5400U; /* power section */
    case FAULT_FOLLOWING_ERROR: return 0x8611U; /* following error */
    case FAULT_CALIBRATION:     return 0x6320U; /* parameter error */
    case FAULT_INTERNAL:        return 0x6100U; /* internal software */
    default:                    return 0x1000U; /* generic error */
    }
}

uint8_t fault_error_register(const fault_mgr_t *fm)
{
    uint8_t reg = 0U;
    const uint32_t a = fm->active;
    if (a == 0U) {
        return 0U;
    }
    reg |= ERRREG_GENERIC;
    if ((a & (FAULT_BIT(FAULT_OVERCURRENT_HW) | FAULT_BIT(FAULT_OVERCURRENT_SW) |
              FAULT_BIT(FAULT_I2T))) != 0U) {
        reg |= ERRREG_CURRENT;
    }
    if ((a & (FAULT_BIT(FAULT_OVERVOLTAGE) | FAULT_BIT(FAULT_UNDERVOLTAGE))) != 0U) {
        reg |= ERRREG_VOLTAGE;
    }
    if ((a & FAULT_BIT(FAULT_OVERTEMP)) != 0U) {
        reg |= ERRREG_TEMPERATURE;
    }
    if ((a & FAULT_BIT(FAULT_COMMS_TIMEOUT)) != 0U) {
        reg |= ERRREG_COMMUNICATION;
    }
    if ((a & FAULT_BIT(FAULT_FOLLOWING_ERROR)) != 0U) {
        reg |= ERRREG_PROFILE;
    }
    if ((a & (FAULT_BIT(FAULT_ENCODER) | FAULT_BIT(FAULT_GATE_DRIVER) |
              FAULT_BIT(FAULT_CALIBRATION) | FAULT_BIT(FAULT_INTERNAL))) != 0U) {
        reg |= ERRREG_MANUFACTURER;
    }
    return reg;
}

void protection_default_cfg(protection_cfg_t *cfg)
{
    cfg->vbus_max = 56.0f;    /* 60 V FETs, 48 V nominal */
    cfg->vbus_min = 10.0f;    /* 12 V minimum supply */
    cfg->vbus_hyst = 1.0f;
    cfg->temp_max = 100.0f;
    cfg->temp_hyst = 10.0f;
    cfg->i_cont = 10.0f;      /* A rms continuous */
    cfg->i_peak = 14.14f;     /* A rms = 20 A amplitude, for t_peak */
    cfg->t_peak = 1.0f;
}

void protection_check(fault_mgr_t *fm, const protection_cfg_t *cfg,
                      float vbus, float temp_c)
{
    const bool ov_now = (fm->condition & FAULT_BIT(FAULT_OVERVOLTAGE)) != 0U;
    const bool uv_now = (fm->condition & FAULT_BIT(FAULT_UNDERVOLTAGE)) != 0U;
    const bool ot_now = (fm->condition & FAULT_BIT(FAULT_OVERTEMP)) != 0U;

    const bool ov = ov_now ? (vbus > (cfg->vbus_max - cfg->vbus_hyst)) : (vbus > cfg->vbus_max);
    const bool uv = uv_now ? (vbus < (cfg->vbus_min + cfg->vbus_hyst)) : (vbus < cfg->vbus_min);
    const bool ot = ot_now ? (temp_c > (cfg->temp_max - cfg->temp_hyst)) : (temp_c > cfg->temp_max);

    fault_set_condition(fm, FAULT_OVERVOLTAGE, ov);
    fault_set_condition(fm, FAULT_UNDERVOLTAGE, uv);
    fault_set_condition(fm, FAULT_OVERTEMP, ot);
}

void i2t_init(i2t_t *m, const protection_cfg_t *cfg)
{
    m->acc = 0.0f;
    m->i_cont_sq = cfg->i_cont * cfg->i_cont;
    m->limit = (cfg->i_peak * cfg->i_peak - m->i_cont_sq) * cfg->t_peak;
}

bool i2t_step(i2t_t *m, float i_rms, float dt)
{
    m->acc += (i_rms * i_rms - m->i_cont_sq) * dt;
    if (m->acc < 0.0f) {
        m->acc = 0.0f;
    }
    return m->acc > m->limit;
}

float i2t_load_percent(const i2t_t *m)
{
    return (m->limit > 0.0f) ? (100.0f * m->acc / m->limit) : 0.0f;
}
