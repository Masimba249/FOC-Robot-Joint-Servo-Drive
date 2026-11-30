/**
 * @file cia402.c
 * @brief CiA 402 device-control state machine.
 *
 * Transition numbers in comments follow IEC 61800-7-201 figure "State
 * machine of the power drive system".
 */
#include "cia402.h"

void cia402_init(cia402_t *sm)
{
    sm->state = CIA402_NOT_READY_TO_SWITCH_ON;
    sm->last_cw = 0U;
    sm->fault_reset_edge = false;
}

cia402_cmd_t cia402_decode(uint16_t cw, uint16_t last_cw)
{
    if (((cw & CW_FAULT_RESET) != 0U) && ((last_cw & CW_FAULT_RESET) == 0U)) {
        return CIA402_CMD_FAULT_RESET;
    }
    if ((cw & 0x0002U) == 0x0000U) {               /* xxxx xx0x */
        return CIA402_CMD_DISABLE_VOLTAGE;
    }
    if ((cw & 0x0006U) == 0x0002U) {               /* xxxx x01x */
        return CIA402_CMD_QUICK_STOP;
    }
    if ((cw & 0x0007U) == 0x0006U) {               /* xxxx x110 */
        return CIA402_CMD_SHUTDOWN;
    }
    if ((cw & 0x000FU) == 0x0007U) {               /* xxxx 0111 */
        return CIA402_CMD_SWITCH_ON;               /* = disable operation from OE */
    }
    if ((cw & 0x000FU) == 0x000FU) {               /* xxxx 1111 */
        return CIA402_CMD_ENABLE_OPERATION;
    }
    return CIA402_CMD_NONE;
}

cia402_state_t cia402_update(cia402_t *sm, uint16_t cw, const cia402_inputs_t *in)
{
    const cia402_cmd_t cmd = cia402_decode(cw, sm->last_cw);
    sm->fault_reset_edge = (cmd == CIA402_CMD_FAULT_RESET);
    sm->last_cw = cw;

    cia402_state_t st = sm->state;

    /* 13: any power state -> fault reaction active on fault. */
    if (in->fault && (st != CIA402_FAULT) && (st != CIA402_FAULT_REACTION_ACTIVE)) {
        st = CIA402_FAULT_REACTION_ACTIVE;
    }

    switch (st) {
    case CIA402_NOT_READY_TO_SWITCH_ON:
        st = CIA402_SWITCH_ON_DISABLED;                          /* 1 */
        break;

    case CIA402_SWITCH_ON_DISABLED:
        if ((cmd == CIA402_CMD_SHUTDOWN) && in->voltage_ok) {
            st = CIA402_READY_TO_SWITCH_ON;                      /* 2 */
        }
        break;

    case CIA402_READY_TO_SWITCH_ON:
        if ((cmd == CIA402_CMD_DISABLE_VOLTAGE) || (cmd == CIA402_CMD_QUICK_STOP)) {
            st = CIA402_SWITCH_ON_DISABLED;                      /* 7 */
        } else if (cmd == CIA402_CMD_SWITCH_ON) {
            st = CIA402_SWITCHED_ON;                             /* 3 */
        } else if (cmd == CIA402_CMD_ENABLE_OPERATION) {
            st = CIA402_SWITCHED_ON;                             /* 3, then 4 next cycle */
        } else {
            /* stay */
        }
        break;

    case CIA402_SWITCHED_ON:
        if ((cmd == CIA402_CMD_DISABLE_VOLTAGE) || (cmd == CIA402_CMD_QUICK_STOP)) {
            st = CIA402_SWITCH_ON_DISABLED;                      /* 10 */
        } else if (cmd == CIA402_CMD_SHUTDOWN) {
            st = CIA402_READY_TO_SWITCH_ON;                      /* 6 */
        } else if (cmd == CIA402_CMD_ENABLE_OPERATION) {
            st = CIA402_OPERATION_ENABLED;                       /* 4 */
        } else {
            /* stay */
        }
        break;

    case CIA402_OPERATION_ENABLED:
        if (cmd == CIA402_CMD_DISABLE_VOLTAGE) {
            st = CIA402_SWITCH_ON_DISABLED;                      /* 9 */
        } else if (cmd == CIA402_CMD_QUICK_STOP) {
            st = CIA402_QUICK_STOP_ACTIVE;                       /* 11 */
        } else if (cmd == CIA402_CMD_SHUTDOWN) {
            st = CIA402_READY_TO_SWITCH_ON;                      /* 8 */
        } else if (cmd == CIA402_CMD_SWITCH_ON) {
            st = CIA402_SWITCHED_ON;                             /* 5 */
        } else {
            /* stay */
        }
        break;

    case CIA402_QUICK_STOP_ACTIVE:
        if ((cmd == CIA402_CMD_DISABLE_VOLTAGE) || in->quick_stop_done) {
            st = CIA402_SWITCH_ON_DISABLED;                      /* 12 */
        } else if (cmd == CIA402_CMD_ENABLE_OPERATION) {
            st = CIA402_OPERATION_ENABLED;                       /* 16 */
        } else {
            /* stay */
        }
        break;

    case CIA402_FAULT_REACTION_ACTIVE:
        if (in->fault_reaction_done) {
            st = CIA402_FAULT;                                   /* 14 */
        }
        break;

    case CIA402_FAULT:
        if ((cmd == CIA402_CMD_FAULT_RESET) && !in->fault) {
            st = CIA402_SWITCH_ON_DISABLED;                      /* 15 */
        }
        break;

    default:
        st = CIA402_FAULT_REACTION_ACTIVE;
        break;
    }

    sm->state = st;
    return st;
}

uint16_t cia402_state_bits(cia402_state_t st)
{
    switch (st) {
    case CIA402_NOT_READY_TO_SWITCH_ON: return 0x0000U;
    case CIA402_SWITCH_ON_DISABLED:     return 0x0040U;
    case CIA402_READY_TO_SWITCH_ON:     return 0x0021U;
    case CIA402_SWITCHED_ON:            return 0x0023U;
    case CIA402_OPERATION_ENABLED:      return 0x0027U;
    case CIA402_QUICK_STOP_ACTIVE:      return 0x0007U;
    case CIA402_FAULT_REACTION_ACTIVE:  return 0x000FU;
    case CIA402_FAULT:                  return 0x0008U;
    default:                            return 0x0008U;
    }
}

bool cia402_power_enabled(cia402_state_t st)
{
    /* Fault reaction is "switch off the bridge" (fail-safe design principle),
     * so FAULT_REACTION_ACTIVE is not a powered state here. */
    return (st == CIA402_OPERATION_ENABLED) ||
           (st == CIA402_QUICK_STOP_ACTIVE);
}

const char *cia402_state_name(cia402_state_t st)
{
    static const char *const names[] = {
        "NOT_READY_TO_SWITCH_ON", "SWITCH_ON_DISABLED", "READY_TO_SWITCH_ON",
        "SWITCHED_ON", "OPERATION_ENABLED", "QUICK_STOP_ACTIVE",
        "FAULT_REACTION_ACTIVE", "FAULT",
    };
    return ((unsigned)st < (sizeof(names) / sizeof(names[0]))) ? names[st] : "?";
}
