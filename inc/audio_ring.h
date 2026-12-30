/*
 * Monotonic-Index Single-Producer / Single-Consumer Byte Ring Buffer
 */
#ifndef __AUDIO_RING_H__
#define __AUDIO_RING_H__

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint8_t *buf;
    uint32_t capacity;  /* Must be power of two */
    uint32_t mask;
    volatile uint32_t wr_abs;
    volatile uint32_t rd_abs;
} audio_ring_t;

bool     audio_ring_init(audio_ring_t *r, uint8_t *storage, uint32_t capacity);
void     audio_ring_reset(audio_ring_t *r);
uint32_t audio_ring_used(const audio_ring_t *r);
uint32_t audio_ring_free(const audio_ring_t *r);
uint32_t audio_ring_write(audio_ring_t *r, const uint8_t *src, uint32_t len);
uint32_t audio_ring_read(audio_ring_t *r, uint8_t *dst, uint32_t len);
uint32_t audio_ring_drop(audio_ring_t *r, uint32_t len);

#ifdef __cplusplus
}
#endif

#endif /* __AUDIO_RING_H__ */
