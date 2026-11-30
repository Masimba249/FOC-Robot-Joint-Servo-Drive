/**
 * @file image_header.h
 * @brief Firmware image header, memory map and image validation.
 *
 * The header sits at a fixed offset (0x200) after the vector table at the
 * start of each slot. tools/sign_image.py fills in size and CRC after the
 * link step; the CRC covers the whole image with the crc32 field as zero.
 */
#ifndef IMAGE_HEADER_H
#define IMAGE_HEADER_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Memory map (STM32G474RE, 512 KB flash). */
#define FLASH_BASE_ADDR       0x08000000UL
#define BOOTLOADER_ADDR       0x08000000UL
#define BOOTLOADER_SIZE       (28UL * 1024UL)
#define BOOTCTL_ADDR          0x08007000UL   /* last 4 KB of the 32 KB boot region:   */
#define BOOTCTL_SIZE          (4UL * 1024UL) /* two 2 KB pages for the record store  */
#define SLOT_A_ADDR           0x08008000UL
#define SLOT_B_ADDR           0x08040000UL
#define SLOT_SIZE             (224UL * 1024UL)
#define CONFIG_ADDR           0x08078000UL
#define CONFIG_SIZE           (32UL * 1024UL)

#define IMAGE_MAGIC           0x53434F46UL   /* "FOCS" little-endian */
#define IMAGE_HEADER_OFFSET   0x200UL
#define IMAGE_HEADER_VERSION  1U

typedef struct {
    uint32_t magic;          /**< IMAGE_MAGIC. */
    uint16_t header_version; /**< IMAGE_HEADER_VERSION. */
    uint16_t header_size;    /**< sizeof(image_header_t). */
    uint32_t fw_version;     /**< (major << 16) | (minor << 8) | patch. */
    uint32_t image_size;     /**< Bytes from slot start, multiple of 8. */
    uint32_t crc32;          /**< zlib CRC-32 of the image, this field zeroed. */
    uint32_t build_time;     /**< Unix time of the build. */
    char     git_hash[16];   /**< NUL-terminated short hash. */
    uint32_t reserved[4];
} image_header_t;

#define IMAGE_HEADER_CRC_OFFSET (IMAGE_HEADER_OFFSET + 16UL)

#define FW_VERSION(maj, min, pat) \
    (((uint32_t)(maj) << 16) | ((uint32_t)(min) << 8) | (uint32_t)(pat))

typedef enum {
    IMAGE_OK = 0,
    IMAGE_ERR_MAGIC,
    IMAGE_ERR_SIZE,
    IMAGE_ERR_CRC,
} image_status_t;

/** Compute the image CRC (header crc field treated as zero). */
uint32_t image_compute_crc(const uint8_t *slot, uint32_t image_size);

/**
 * Validate an image in memory.
 * @param slot      Start of the slot (vector table).
 * @param slot_size Maximum image size.
 * @param hdr       Optional copy of the header (may be NULL).
 */
image_status_t image_validate(const uint8_t *slot, uint32_t slot_size, image_header_t *hdr);

#ifdef __cplusplus
}
#endif

#endif /* IMAGE_HEADER_H */
