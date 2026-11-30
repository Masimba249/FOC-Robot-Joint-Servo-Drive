/**
 * @file config_store.h
 * @brief Wear-levelled record store on two flash sectors (EEPROM emulation).
 *
 * Each save appends a record {header, payload} to the active sector. When the
 * active sector is full, the other sector is erased and the record is written
 * there with a higher sequence number. Loading picks the newest record with a
 * valid CRC, so a power loss during a write falls back to the previous one.
 *
 * Flash access goes through flash_if_t, so the same code runs on the MCU and
 * against a RAM-backed fake in unit tests.
 */
#ifndef CONFIG_STORE_H
#define CONFIG_STORE_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CFG_PROGRAM_UNIT 8U    /* STM32G4 programs 64-bit double words */

typedef struct {
    /** Erase [addr, addr+size). Returns true on success. */
    bool (*erase)(uint32_t addr, uint32_t size);
    /** Program len bytes (multiple of CFG_PROGRAM_UNIT) at addr. */
    bool (*program)(uint32_t addr, const void *data, uint32_t len);
    /** Read len bytes from addr. */
    void (*read)(uint32_t addr, void *data, uint32_t len);
} flash_if_t;

typedef struct {
    const flash_if_t *flash;
    uint32_t sector_addr[2];
    uint32_t sector_size;
    uint32_t magic;          /**< Distinguishes different stores. */
    /* runtime */
    uint8_t active;          /**< Sector holding the newest record. */
    uint32_t write_offset;   /**< Next free offset in the active sector. */
    uint32_t seq;            /**< Sequence number of the newest record. */
    bool has_record;
} config_store_t;

void cfgstore_init(config_store_t *cs, const flash_if_t *flash,
                   uint32_t sector0, uint32_t sector1, uint32_t sector_size,
                   uint32_t magic);

/**
 * Scan both sectors and locate the newest valid record.
 * @param out      Buffer for the payload (may be NULL to only scan).
 * @param max_len  Size of out.
 * @param out_len  Payload length found (may be NULL).
 * @param version  Payload version found (may be NULL).
 * @return true if a valid record was found.
 */
bool cfgstore_load(config_store_t *cs, void *out, uint16_t max_len,
                   uint16_t *out_len, uint16_t *version);

/** Append a new record. */
bool cfgstore_save(config_store_t *cs, const void *data, uint16_t len, uint16_t version);

/** Erase both sectors. */
bool cfgstore_erase_all(config_store_t *cs);

#ifdef __cplusplus
}
#endif

#endif /* CONFIG_STORE_H */
