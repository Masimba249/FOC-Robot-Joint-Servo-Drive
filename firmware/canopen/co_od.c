/**
 * @file co_od.c
 * @brief Object dictionary lookup and checked writes.
 */
#include "co_od.h"

#include <string.h>

static uint32_t key(uint16_t index, uint8_t sub)
{
    return ((uint32_t)index << 8) | (uint32_t)sub;
}

const co_od_entry_t *co_od_find(const co_od_t *od, uint16_t index, uint8_t sub,
                                uint32_t *abort)
{
    const uint32_t k = key(index, sub);
    int32_t lo = 0;
    int32_t hi = (int32_t)od->count - 1;
    bool index_seen = false;

    while (lo <= hi) {
        const int32_t mid = lo + ((hi - lo) / 2);
        const co_od_entry_t *e = &od->entries[mid];
        const uint32_t km = key(e->index, e->sub);
        if (e->index == index) {
            index_seen = true;
        }
        if (km == k) {
            return e;
        }
        if (km < k) {
            lo = mid + 1;
        } else {
            hi = mid - 1;
        }
    }

    if (abort != NULL) {
        /* Neighbours of the insertion point tell us whether the index exists. */
        if (!index_seen) {
            if ((lo < (int32_t)od->count) && (od->entries[lo].index == index)) {
                index_seen = true;
            }
            if ((lo > 0) && (od->entries[lo - 1].index == index)) {
                index_seen = true;
            }
        }
        *abort = index_seen ? CO_SDO_ABORT_NO_SUB : CO_SDO_ABORT_NO_OBJECT;
    }
    return NULL;
}

bool co_od_check(const co_od_t *od)
{
    for (uint16_t i = 1U; i < od->count; i++) {
        if (key(od->entries[i - 1U].index, od->entries[i - 1U].sub) >=
            key(od->entries[i].index, od->entries[i].sub)) {
            return false;
        }
    }
    return true;
}

size_t co_od_length(const co_od_entry_t *e)
{
    if (e->type == (uint8_t)CO_T_VSTRING) {
        const char *s = (const char *)e->data;
        size_t n = 0U;
        while ((n < e->size) && (s[n] != '\0')) {
            n++;
        }
        return n;
    }
    return e->size;
}

uint32_t co_od_write(const co_od_entry_t *e, const void *val, size_t len)
{
    if ((e->flags & CO_ACC_W) == 0U) {
        return CO_SDO_ABORT_READ_ONLY;
    }
    if (e->type == (uint8_t)CO_T_DOMAIN) {
        if (e->on_domain == NULL) {
            return CO_SDO_ABORT_UNSUPPORTED;
        }
        return e->on_domain(e, 0U, (const uint8_t *)val, len, (uint32_t)len, true);
    }
    if (e->type == (uint8_t)CO_T_VSTRING) {
        if (len > e->size) {
            return CO_SDO_ABORT_LEN_HIGH;
        }
    } else if (len != e->size) {
        return (len > e->size) ? CO_SDO_ABORT_LEN_HIGH : CO_SDO_ABORT_LEN_LOW;
    } else {
        /* size matches */
    }

    if (e->on_write != NULL) {
        const uint32_t rc = e->on_write(e, val, len);
        if (rc != CO_SDO_OK) {
            return rc;
        }
    }
    if (e->data != NULL) {
        memcpy(e->data, val, len);
        if ((e->type == (uint8_t)CO_T_VSTRING) && (len < e->size)) {
            ((uint8_t *)e->data)[len] = 0U;
        }
    }
    return CO_SDO_OK;
}
