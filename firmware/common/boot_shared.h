/**
 * @file boot_shared.h
 * @brief Data shared between bootloader and application across a reset.
 *
 * g_boot_request lives in a .noinit RAM section at the same address in
 * both linker scripts, so a value written before NVIC_SystemReset() is
 * still there when the bootloader starts.
 */
#ifndef BOOT_SHARED_H
#define BOOT_SHARED_H

#include <stdint.h>

#define BOOT_REQUEST_MAGIC   0xB00710ADUL   /* "stay in the bootloader" */
#define BOOTCTL_STORE_MAGIC  0xB0C7B0C7UL   /* record-store magic for boot control */
#define CONFIG_STORE_MAGIC   0xC0F16A1AUL   /* record-store magic for parameters */

extern volatile uint32_t g_boot_request;

#endif /* BOOT_SHARED_H */
