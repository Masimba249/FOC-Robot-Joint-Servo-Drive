/**
 * @file image_header.c
 * @brief Image validation shared by the bootloader, application and host tools.
 */
#include "image_header.h"
#include "crc32.h"

#include <string.h>

uint32_t image_compute_crc(const uint8_t *slot, uint32_t image_size)
{
    static const uint8_t zeros[4] = { 0U, 0U, 0U, 0U };
    uint32_t crc = CRC32_INIT;
    crc = crc32_update(crc, slot, IMAGE_HEADER_CRC_OFFSET);
    crc = crc32_update(crc, zeros, sizeof(zeros));
    crc = crc32_update(crc, slot + IMAGE_HEADER_CRC_OFFSET + 4UL,
                       image_size - (IMAGE_HEADER_CRC_OFFSET + 4UL));
    return crc32_final(crc);
}

image_status_t image_validate(const uint8_t *slot, uint32_t slot_size, image_header_t *hdr)
{
    image_header_t h;
    memcpy(&h, slot + IMAGE_HEADER_OFFSET, sizeof(h));
    if (hdr != NULL) {
        *hdr = h;
    }

    if ((h.magic != IMAGE_MAGIC) || (h.header_version != IMAGE_HEADER_VERSION)) {
        return IMAGE_ERR_MAGIC;
    }
    if ((h.image_size < (IMAGE_HEADER_OFFSET + sizeof(image_header_t))) ||
        (h.image_size > slot_size)) {
        return IMAGE_ERR_SIZE;
    }
    if (image_compute_crc(slot, h.image_size) != h.crc32) {
        return IMAGE_ERR_CRC;
    }
    return IMAGE_OK;
}
