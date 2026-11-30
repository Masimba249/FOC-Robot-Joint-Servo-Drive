/**
 * @file cia402.h
 * @brief CiA 402 (IEC 61800-7-201) power drive state machine.
 *
 * Pure logic: decodes the controlword (0x6040), runs the device-control
 * state machine and builds the state bits of the statusword (0x6041).
 */
#ifndef CIA402_H
#define CIA402_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    CIA402_NOT_READY_TO_SWITCH_ON = 0,
    CIA402_SWITCH_ON_DISABLED,
    CIA402_READY_TO_SWITCH_ON,
    CIA402_SWITCHED_ON,
    CIA402_OPERATION_ENABLED,
    CIA402_QUICK_STOP_ACTIVE,
    CIA402_FAULT_REACTION_ACTIVE,
    CIA402_FAULT,
} cia402_state_t;

/* Controlword bits */
#define CW_SWITCH_ON        (1U << 0)
#define CW_ENABLE_VOLTAGE   (1U << 1)
#define CW_QUICK_STOP       (1U << 2)   /* active low */
#define CW_ENABLE_OPERATION (1U << 3)
#define CW_NEW_SETPOINT     (1U << 4)   /* PP mode; homing: start */
#define CW_CHANGE_IMMEDIATE (1U << 5)   /* PP mode */
#define CW_ABS_REL          (1U << 6)   /* PP mode: 1 = relative */
#define CW_FAULT_RESET      (1U << 7)
#define CW_HALT             (1U << 8)

/* Statusword bits */
#define SW_READY_TO_SWITCH_ON (1U << 0)
#define SW_SWITCHED_ON        (1U << 1)
#define SW_OPERATION_ENABLED  (1U << 2)
#define SW_FAULT              (1U << 3)
#define SW_VOLTAGE_ENABLED    (1U << 4)
#define SW_QUICK_STOP         (1U << 5)   /* active low */
#define SW_SWITCH_ON_DISABLED (1U << 6)
#define SW_WARNING            (1U << 7)
#define SW_REMOTE             (1U << 9)
#define SW_TARGET_REACHED     (1U << 10)
#define SW_INTERNAL_LIMIT     (1U << 11)
#define SW_OMS_BIT12          (1U << 12)  /* PP: set-point ack; CSx: target ignored/followed; homing: attained */
#define SW_OMS_BIT13          (1U << 13)  /* PP/CSP: following error; homing: error */

/* Device-control commands decoded from the controlword. */
typedef enum {
    CIA402_CMD_NONE = 0,
    CIA402_CMD_SHUTDOWN,
    CIA402_CMD_SWITCH_ON,
    CIA402_CMD_ENABLE_OPERATION,   /* also "switch on + enable operation" */
    CIA402_CMD_DISABLE_VOLTAGE,
    CIA402_CMD_QUICK_STOP,
    CIA402_CMD_DISABLE_OPERATION,
    CIA402_CMD_FAULT_RESET,
} cia402_cmd_t;

typedef struct {
    cia402_state_t state;
    uint16_t last_cw;
    bool fault_reset_edge;   /**< Rising edge seen on bit 7 this update. */
} cia402_t;

/** Inputs from the rest of the drive, sampled each update. */
typedef struct {
    bool fault;               /**< Any latched fault is active. */
    bool fault_reaction_done; /**< Fault stop finished; bridge may switch off. */
    bool quick_stop_done;     /**< Quick-stop ramp finished. */
    bool voltage_ok;          /**< DC link within limits (needed to leave SOD). */
} cia402_inputs_t;

void cia402_init(cia402_t *sm);

/** Decode a controlword into a device-control command (edge for fault reset). */
cia402_cmd_t cia402_decode(uint16_t cw, uint16_t last_cw);

/** Run the state machine once with the latest controlword. Returns the new state. */
cia402_state_t cia402_update(cia402_t *sm, uint16_t cw, const cia402_inputs_t *in);

/** State bits of the statusword (bits 0-6). OR in bits 7-15 separately. */
uint16_t cia402_state_bits(cia402_state_t st);

/** True in states where the power stage must be energised. */
bool cia402_power_enabled(cia402_state_t st);

/** True when set-points are followed (operation enabled). */
static inline bool cia402_operation_enabled(cia402_state_t st)
{
    return st == CIA402_OPERATION_ENABLED;
}

const char *cia402_state_name(cia402_state_t st);

#ifdef __cplusplus
}
#endif

#endif /* CIA402_H */
