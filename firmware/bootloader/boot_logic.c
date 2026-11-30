/**
 * @file boot_logic.c
 * @brief A/B update decision logic.
 */
#include "boot_logic.h"

#include <string.h>

boot_action_t boot_decide(const bootctl_t *ctl, bool a_valid, bool b_valid,
                          bool force_stay, bootctl_t *next)
{
    *next = *ctl;

    if (force_stay) {
        return BOOT_ACT_STAY;
    }

    switch ((boot_state_t)ctl->state) {
    case BOOT_STATE_UPDATE_PENDING:
        if (b_valid) {
            /* Install: the new image goes to A, the old one is kept in B. */
            next->state = BOOT_STATE_TESTING;
            next->boot_count = 1U;
            return BOOT_ACT_SWAP;
        }
        next->state = BOOT_STATE_NORMAL;      /* download was corrupted */
        return a_valid ? BOOT_ACT_JUMP_APP : BOOT_ACT_STAY;

    case BOOT_STATE_TESTING:
        if (a_valid && (ctl->boot_count < BOOT_MAX_TRIES)) {
            next->boot_count = ctl->boot_count + 1U;
            return BOOT_ACT_JUMP_APP;
        }
        /* Not confirmed in time (or A is broken): roll back if possible. */
        next->state = BOOT_STATE_NORMAL;
        next->boot_count = 0U;
        if (b_valid) {
            return BOOT_ACT_SWAP;
        }
        return a_valid ? BOOT_ACT_JUMP_APP : BOOT_ACT_STAY;

    case BOOT_STATE_NORMAL:
    default:
        next->state = BOOT_STATE_NORMAL;
        next->boot_count = 0U;
        if (a_valid) {
            return BOOT_ACT_JUMP_APP;
        }
        if (b_valid) {
            return BOOT_ACT_SWAP;             /* recover from the spare image */
        }
        return BOOT_ACT_STAY;
    }
}

void boot_confirm(bootctl_t *ctl)
{
    ctl->state = BOOT_STATE_NORMAL;
    ctl->boot_count = 0U;
}

void boot_mark_pending(bootctl_t *ctl, uint32_t version)
{
    ctl->state = BOOT_STATE_UPDATE_PENDING;
    ctl->boot_count = 0U;
    ctl->pending_version = version;
}
