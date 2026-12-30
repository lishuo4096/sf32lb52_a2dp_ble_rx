/*
 * Monotonic-Index Single-Producer / Single-Consumer Byte Ring Buffer
 * Replicated from esp32s31_a2dp_ble_rx for SF32LB52
 */

#include "audio_ring.h"
#include <string.h>

static inline uint32_t min_u32(uint32_t a, uint32_t b)
{
    return (a < b) ? a : b;
}

bool audio_ring_init(audio_ring_t *r, uint8_t *storage, uint32_t capacity)
{
    if (r == NULL || storage == NULL || capacity == 0u || (capacity & (capacity - 1u)) != 0u) {
        return false;
    }
    r->buf      = storage;
    r->capacity = capacity;
    r->mask     = capacity - 1u;
    r->wr_abs   = 0u;
    r->rd_abs   = 0u;
    return true;
}

void audio_ring_reset(audio_ring_t *r)
{
    if (r == NULL) {
        return;
    }
    r->wr_abs = 0u;
    r->rd_abs = 0u;
}

uint32_t audio_ring_used(const audio_ring_t *r)
{
    if (r == NULL) {
        return 0u;
    }
    return r->wr_abs - r->rd_abs;
}

uint32_t audio_ring_free(const audio_ring_t *r)
{
    if (r == NULL) {
        return 0u;
    }
    return r->capacity - (r->wr_abs - r->rd_abs);
}

uint32_t audio_ring_write(audio_ring_t *r, const uint8_t *src, uint32_t len)
{
    if (r == NULL || src == NULL || len == 0u) {
        return 0u;
    }
    const uint32_t wr         = r->wr_abs;
    const uint32_t rd         = r->rd_abs;
    const uint32_t free_bytes = r->capacity - (wr - rd);
    const uint32_t n          = min_u32(len, free_bytes);
    if (n == 0u) {
        return 0u;
    }

    const uint32_t idx   = wr & r->mask;
    const uint32_t first = min_u32(n, r->capacity - idx);
    memcpy(r->buf + idx, src, first);
    if (n > first) {
        memcpy(r->buf, src + first, n - first);
    }

    __asm__ volatile("" ::: "memory");
    r->wr_abs = wr + n;
    return n;
}

uint32_t audio_ring_read(audio_ring_t *r, uint8_t *dst, uint32_t len)
{
    if (r == NULL || dst == NULL || len == 0u) {
        return 0u;
    }
    const uint32_t wr   = r->wr_abs;
    const uint32_t rd   = r->rd_abs;
    const uint32_t used = wr - rd;
    const uint32_t n    = min_u32(len, used);
    if (n == 0u) {
        return 0u;
    }

    const uint32_t idx   = rd & r->mask;
    const uint32_t first = min_u32(n, r->capacity - idx);
    memcpy(dst, r->buf + idx, first);
    if (n > first) {
        memcpy(dst + first, r->buf, n - first);
    }

    __asm__ volatile("" ::: "memory");
    r->rd_abs = rd + n;
    return n;
}

uint32_t audio_ring_drop(audio_ring_t *r, uint32_t len)
{
    if (r == NULL || len == 0u) {
        return 0u;
    }
    const uint32_t wr = r->wr_abs;
    const uint32_t rd = r->rd_abs;
    const uint32_t n  = min_u32(len, wr - rd);
    __asm__ volatile("" ::: "memory");
    r->rd_abs = rd + n;
    return n;
}
