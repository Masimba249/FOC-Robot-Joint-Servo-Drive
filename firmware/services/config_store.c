/**
 * @file config_store.c
 * @brief Two-sector wear-levelled record store.
 */
#include "config_store.h"
#include "crc32.h"

#include <string.h>

#define BLANK_WORD 0xFFFFFFFFUL

typedef struct {
    uint32_t magic;
    uint32_t seq;
    uint16_t len;
    uint16_t version;
    uint32_t crc;     /* CRC over seq, len, version and payload */
} rec_hdr_t;

_Static_assert(sizeof(rec_hdr_t) == 16U, "record header must be 16 bytes");

static uint32_t pad_len(uint32_t len)
{
    return (len + (CFG_PROGRAM_UNIT - 1U)) & ~(CFG_PROGRAM_UNIT - 1U);
}

static uint32_t record_crc(const config_store_t *cs, const rec_hdr_t *h, uint32_t payload_addr,
                           const void *payload_ram)
{
    uint32_t crc = CRC32_INIT;
    crc = crc32_update(crc, &h->seq, sizeof(h->seq));
    crc = crc32_update(crc, &h->len, sizeof(h->len));
    crc = crc32_update(crc, &h->version, sizeof(h->version));
    if (payload_ram != NULL) {
        crc = crc32_update(crc, payload_ram, h->len);
    } else {
        uint8_t chunk[32];
        uint32_t done = 0U;
        while (done < h->len) {
            uint32_t n = (uint32_t)h->len - done;
            if (n > sizeof(chunk)) {
                n = sizeof(chunk);
            }
            cs->flash->read(payload_addr + done, chunk, n);
            crc = crc32_update(crc, chunk, n);
            done += n;
        }
    }
    return crc32_final(crc);
}

typedef struct {
    bool found;
    uint32_t seq;
    uint32_t payload_addr;
    uint16_t len;
    uint16_t version;
    uint32_t end;      /* first free offset in the sector */
} scan_result_t;

static void scan_sector(const config_store_t *cs, uint8_t sector, scan_result_t *r)
{
    const uint32_t base = cs->sector_addr[sector];
    uint32_t off = 0U;
    r->found = false;
    r->seq = 0U;

    while ((off + sizeof(rec_hdr_t)) <= cs->sector_size) {
        rec_hdr_t h;
        cs->flash->read(base + off, &h, sizeof(h));
        if (h.magic == BLANK_WORD) {
            break;                                  /* free space starts here */
        }
        const uint32_t total = (uint32_t)sizeof(rec_hdr_t) + pad_len(h.len);
        if ((h.magic != cs->magic) || ((off + total) > cs->sector_size)) {
            off = cs->sector_size;                  /* unknown content: sector is full */
            break;
        }
        const uint32_t paddr = base + off + (uint32_t)sizeof(rec_hdr_t);
        if (record_crc(cs, &h, paddr, NULL) == h.crc) {
            if (!r->found || (h.seq > r->seq)) {
                r->found = true;
                r->seq = h.seq;
                r->payload_addr = paddr;
                r->len = h.len;
                r->version = h.version;
            }
        }
        off += total;
    }
    r->end = off;
}

void cfgstore_init(config_store_t *cs, const flash_if_t *flash,
                   uint32_t sector0, uint32_t sector1, uint32_t sector_size,
                   uint32_t magic)
{
    cs->flash = flash;
    cs->sector_addr[0] = sector0;
    cs->sector_addr[1] = sector1;
    cs->sector_size = sector_size;
    cs->magic = magic;
    cs->active = 0U;
    cs->write_offset = 0U;
    cs->seq = 0U;
    cs->has_record = false;
}

bool cfgstore_load(config_store_t *cs, void *out, uint16_t max_len,
                   uint16_t *out_len, uint16_t *version)
{
    scan_result_t r[2];
    scan_sector(cs, 0U, &r[0]);
    scan_sector(cs, 1U, &r[1]);

    uint8_t best = 0U;
    if (r[1].found && (!r[0].found || (r[1].seq > r[0].seq))) {
        best = 1U;
    }

    cs->active = best;
    cs->write_offset = r[best].end;
    cs->has_record = r[best].found;
    cs->seq = r[best].found ? r[best].seq : 0U;

    if (!r[best].found) {
        return false;
    }
    if (out_len != NULL) {
        *out_len = r[best].len;
    }
    if (version != NULL) {
        *version = r[best].version;
    }
    if (out != NULL) {
        const uint16_t n = (r[best].len < max_len) ? r[best].len : max_len;
        cs->flash->read(r[best].payload_addr, out, n);
    }
    return true;
}

static bool write_record(config_store_t *cs, uint32_t addr, const rec_hdr_t *h,
                         const void *data)
{
    if (!cs->flash->program(addr, h, sizeof(*h))) {
        return false;
    }
    const uint32_t full = (uint32_t)h->len & ~(CFG_PROGRAM_UNIT - 1U);
    const uint32_t rest = (uint32_t)h->len - full;
    const uint32_t paddr = addr + (uint32_t)sizeof(*h);
    if ((full > 0U) && !cs->flash->program(paddr, data, full)) {
        return false;
    }
    if (rest > 0U) {
        uint8_t tail[CFG_PROGRAM_UNIT];
        memset(tail, 0xFF, sizeof(tail));
        memcpy(tail, (const uint8_t *)data + full, rest);
        if (!cs->flash->program(paddr + full, tail, CFG_PROGRAM_UNIT)) {
            return false;
        }
    }
    return true;
}

bool cfgstore_save(config_store_t *cs, const void *data, uint16_t len, uint16_t version)
{
    const uint32_t need = (uint32_t)sizeof(rec_hdr_t) + pad_len(len);
    if (need > cs->sector_size) {
        return false;
    }

    rec_hdr_t h;
    h.magic = cs->magic;
    h.seq = cs->seq + 1U;
    h.len = len;
    h.version = version;
    h.crc = record_crc(cs, &h, 0U, data);

    if ((cs->write_offset + need) > cs->sector_size) {
        const uint8_t other = (uint8_t)(cs->active ^ 1U);
        if (!cs->flash->erase(cs->sector_addr[other], cs->sector_size)) {
            return false;
        }
        cs->active = other;
        cs->write_offset = 0U;
    }

    const uint32_t addr = cs->sector_addr[cs->active] + cs->write_offset;
    /* Advance even on failure so a half-written record is never reused. */
    cs->write_offset += need;
    if (!write_record(cs, addr, &h, data)) {
        return false;
    }
    cs->seq = h.seq;
    cs->has_record = true;
    return true;
}

bool cfgstore_erase_all(config_store_t *cs)
{
    const bool ok0 = cs->flash->erase(cs->sector_addr[0], cs->sector_size);
    const bool ok1 = cs->flash->erase(cs->sector_addr[1], cs->sector_size);
    cs->active = 0U;
    cs->write_offset = 0U;
    cs->seq = 0U;
    cs->has_record = false;
    return ok0 && ok1;
}
