/**
 * @file fault.h
 * @brief Fault manager: latching, CiA 301/402 error codes, protection checks.
 *
 * Hardware over-current is handled by the TIM1 break input (bridge off in
 * < 1 us); this module latches it for reporting. Everything else is checked
 * here from the supervisor task (100 Hz) or the control ISR.
 */
#ifndef FAULT_H
#define FAULT_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    FAULT_OVERCURRENT_HW = 0,
    FAULT_OVERCURRENT_SW,
    FAULT_OVERVOLTAGE,
    FAULT_UNDERVOLTAGE,
    FAULT_OVERTEMP,
    FAULT_I2T,
    FAULT_ENCODER,
    FAULT_COMMS_TIMEOUT,
    FAULT_GATE_DRIVER,
    FAULT_FOLLOWING_ERROR,
    FAULT_CALIBRATION,
    FAULT_INTERNAL,
    FAULT_COUNT
} fault_id_t;

#define FAULT_BIT(id) (1UL << (uint32_t)(id))

/* CiA 301 error register (0x1001) bits. */
#define ERRREG_GENERIC       (1U << 0)
#define ERRREG_CURRENT       (1U << 1)
#define ERRREG_VOLTAGE       (1U << 2)
#define ERRREG_TEMPERATURE   (1U << 3)
#define ERRREG_COMMUNICATION (1U << 4)
#define ERRREG_PROFILE       (1U << 5)
#define ERRREG_MANUFACTURER  (1U << 7)

typedef struct {
    uint32_t active;     /**< Latched faults. */
    uint32_t pending;    /**< Raised but not yet reported (EMCY). */
    uint32_t condition;  /**< Fault conditions currently present. */
    uint16_t last_code;  /**< Most recent error code (0x603F). */
} fault_mgr_t;

/** Protection thresholds. */
typedef struct {
    float vbus_max;       /**< Over-voltage trip [V]. */
    float vbus_min;       /**< Under-voltage trip [V]. */
    float vbus_hyst;      /**< Hysteresis for clearing [V]. */
    float temp_max;       /**< Power-stage temperature trip [degC]. */
    float temp_hyst;      /**< [degC]. */
    float i_cont;         /**< Continuous current [A rms]. */
    float i_peak;         /**< Peak current [A]. */
    float t_peak;         /**< Time allowed at peak [s]. */
} protection_cfg_t;

/** I^2t thermal model of the power stage / winding. */
typedef struct {
    float acc;        /**< Accumulated (i^2 - i_cont^2) * dt. */
    float limit;      /**< (i_peak^2 - i_cont^2) * t_peak. */
    float i_cont_sq;
} i2t_t;

void fault_init(fault_mgr_t *fm);

/** Latch a fault (ISR-safe if called with interrupts masked by the caller). */
void fault_raise(fault_mgr_t *fm, fault_id_t id);

/** Update whether a fault condition is still present (for reset gating). */
void fault_set_condition(fault_mgr_t *fm, fault_id_t id, bool present);

/** True if any fault is latched. */
static inline bool fault_any(const fault_mgr_t *fm)
{
    return fm->active != 0U;
}

/**
 * Try to clear latched faults (CiA 402 fault reset). Faults whose condition
 * is still present stay latched.
 * @return true if no faults remain.
 */
bool fault_reset(fault_mgr_t *fm);

/** Pop one pending fault for EMCY transmission; returns false if none. */
bool fault_pop_pending(fault_mgr_t *fm, fault_id_t *id);

/** CiA 301/402 error code for a fault. */
uint16_t fault_error_code(fault_id_t id);

/** CiA 301 error register (0x1001) from the active faults. */
uint8_t fault_error_register(const fault_mgr_t *fm);

void protection_default_cfg(protection_cfg_t *cfg);

/** Check bus voltage and temperature; raises/clears conditions. */
void protection_check(fault_mgr_t *fm, const protection_cfg_t *cfg,
                      float vbus, float temp_c);

void i2t_init(i2t_t *m, const protection_cfg_t *cfg);

/**
 * Integrate the I^2t model.
 * @param i_rms  Current magnitude (|i_dq| / sqrt(2) for amplitude-invariant dq).
 * @return true when the limit is exceeded.
 */
bool i2t_step(i2t_t *m, float i_rms, float dt);

/** Thermal load in percent of the limit. */
float i2t_load_percent(const i2t_t *m);

#ifdef __cplusplus
}
#endif

#endif /* FAULT_H */
