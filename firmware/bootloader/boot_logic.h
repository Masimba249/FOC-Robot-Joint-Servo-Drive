/**
 * @file boot_logic.h
 * @brief A/B update decision logic (pure, unit-tested on the PC).
 *
 * Boot control state is stored as records in the BOOTCTL flash page:
 *
 *   NORMAL          slot A is the confirmed image
 *   UPDATE_PENDING  slot B holds a verified new image -> swap A<->B
 *   TESTING         the new image is in A, old image in B; the application
 *                   must confirm within BOOT_MAX_TRIES boots or the
 *                   bootloader swaps back (rollback)
 */
#ifndef BOOT_LOGIC_H
#define BOOT_LOGIC_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BOOT_MAX_TRIES 3U
#define BOOTCTL_MAGIC  0xB007C7A1UL

typedef enum {
    BOOT_STATE_NORMAL = 0,
    BOOT_STATE_UPDATE_PENDING = 1,
    BOOT_STATE_TESTING = 2,
} boot_state_t;

typedef struct {
    uint32_t state;        /**< boot_state_t */
    uint32_t boot_count;   /**< Boots since entering TESTING. */
    uint32_t pending_version;
    uint32_t reserved;
} bootctl_t;

typedef enum {
    BOOT_ACT_JUMP_APP = 0,   /**< Start slot A. */
    BOOT_ACT_SWAP,           /**< Exchange A and B, then start A. */
    BOOT_ACT_STAY,           /**< Stay in the bootloader (no valid image / requested). */
} boot_action_t;

/**
 * Decide what to do at reset.
 * @param ctl        Current boot control record.
 * @param a_valid    Slot A passes header + CRC check.
 * @param b_valid    Slot B passes header + CRC check.
 * @param force_stay Boot pin held or the application requested the bootloader.
 * @param next       Boot control record to store before acting.
 */
boot_action_t boot_decide(const bootctl_t *ctl, bool a_valid, bool b_valid,
                          bool force_stay, bootctl_t *next);

/** Record the application writes after its self-test passes. */
void boot_confirm(bootctl_t *ctl);

/** Record the bootloader writes after a complete, verified download to slot B. */
void boot_mark_pending(bootctl_t *ctl, uint32_t version);

#ifdef __cplusplus
}
#endif

#endif /* BOOT_LOGIC_H */
