/**
 * @file flash_g4.h
 * @brief STM32G4 internal flash erase/program (dual-bank, 2 KB pages,
 *        64-bit double-word programming). Implements flash_if_t.
 *
 * Code that runs while the same bank is erased stalls the CPU; this is
 * acceptable for parameter saves (bridge off) and the bootloader. Functions
 * are placed in RAM (.ramfunc) so bank-1 operations do not stall fetches.
 */
#ifndef FLASH_G4_H
#define FLASH_G4_H

#include <stdbool.h>
#include <stdint.h>
#include "config_store.h"

#define FLASH_PAGE_SIZE 2048UL

bool flash_erase(uint32_t addr, uint32_t size);
bool flash_program(uint32_t addr, const void *data, uint32_t len);
void flash_read(uint32_t addr, void *data, uint32_t len);

extern const flash_if_t g_flash_if;

#endif /* FLASH_G4_H */
