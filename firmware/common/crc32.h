/**
 * @file crc32.h
 * @brief CRC-32 (IEEE 802.3 / zlib): poly 0x04C11DB7 reflected, init and
 *        final XOR 0xFFFFFFFF. Matches Python's zlib.crc32().
 */
#ifndef CRC32_H
#define CRC32_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CRC32_INIT 0xFFFFFFFFUL

/** Continue a running CRC (start with CRC32_INIT, finish with crc32_final). */
uint32_t crc32_update(uint32_t crc, const void *data, size_t len);

static inline uint32_t crc32_final(uint32_t crc)
{
    return crc ^ 0xFFFFFFFFUL;
}

/** One-shot CRC. */
static inline uint32_t crc32(const void *data, size_t len)
{
    return crc32_final(crc32_update(CRC32_INIT, data, len));
}

#ifdef __cplusplus
}
#endif

#endif /* CRC32_H */
