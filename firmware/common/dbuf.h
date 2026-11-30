/**
 * @file dbuf.h
 * @brief Lock-free double buffer for exchanging structs between the 20 kHz
 *        control ISR and RTOS tasks on a single-core MCU.
 *
 * One writer and one reader. The writer fills the inactive buffer, then
 * publishes it by incrementing a sequence counter. The reader copies the
 * published buffer and re-checks the counter; if the writer published again
 * during the copy, the reader retries.
 *
 *  - Setpoints (task -> ISR): the ISR can never be pre-empted by the task,
 *    so its read always succeeds on the first attempt.
 *  - Telemetry (ISR -> task): the task may be interrupted mid-copy; the
 *    sequence check detects that and the task copies again. The ISR never
 *    waits, so no locks are taken inside the control loop.
 */
#ifndef DBUF_H
#define DBUF_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

#if defined(__GNUC__) || defined(__clang__)
#define DBUF_BARRIER() __asm__ volatile("" ::: "memory")
#else
#define DBUF_BARRIER() do { } while (0)
#endif

typedef struct {
    volatile uint32_t seq;   /**< Incremented on every publish. */
    void *buf[2];
    size_t size;
} dbuf_t;

static inline void dbuf_init(dbuf_t *db, void *a, void *b, size_t size)
{
    db->seq = 0U;
    db->buf[0] = a;
    db->buf[1] = b;
    db->size = size;
    memset(a, 0, size);
    memset(b, 0, size);
}

/** Writer: publish a new value. Never blocks. */
static inline void dbuf_write(dbuf_t *db, const void *src)
{
    const uint32_t next = db->seq + 1U;
    memcpy(db->buf[next & 1U], src, db->size);
    DBUF_BARRIER();
    db->seq = next;
    DBUF_BARRIER();
}

/**
 * Reader: copy the latest published value.
 * @param max_tries Retry limit (>= 1).
 * @return true if a consistent copy was obtained.
 */
static inline bool dbuf_read(const dbuf_t *db, void *dst, uint32_t max_tries)
{
    for (uint32_t i = 0U; i < max_tries; i++) {
        const uint32_t s0 = db->seq;
        DBUF_BARRIER();
        memcpy(dst, db->buf[s0 & 1U], db->size);
        DBUF_BARRIER();
        if (db->seq == s0) {
            return true;
        }
    }
    return false;
}

#ifdef __cplusplus
}
#endif

#endif /* DBUF_H */
