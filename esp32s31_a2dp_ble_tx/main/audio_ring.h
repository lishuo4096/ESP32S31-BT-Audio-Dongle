/*
 * Monotonic-Index Single-Producer / Single-Consumer Byte Ring Buffer
 *
 * Uses uint32_t wr_abs and rd_abs monotonic counters (power-of-two capacity)
 * so buffer occupancy is always (wr_abs - rd_abs) without modulo ambiguity.
 */
#pragma once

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

/**
 * @brief Initialize ring buffer over caller-provided storage.
 * @param capacity Power-of-two byte size.
 */
bool audio_ring_init(audio_ring_t *r, uint8_t *storage, uint32_t capacity);

/**
 * @brief Clear contents by resetting monotonic indices.
 */
void audio_ring_reset(audio_ring_t *r);

uint32_t audio_ring_used(const audio_ring_t *r);
uint32_t audio_ring_free(const audio_ring_t *r);

/**
 * @brief Write up to `len` bytes. Returns actual bytes written.
 */
uint32_t audio_ring_write(audio_ring_t *r, const uint8_t *src, uint32_t len);

/**
 * @brief Read up to `len` bytes. Returns actual bytes read.
 */
uint32_t audio_ring_read(audio_ring_t *r, uint8_t *dst, uint32_t len);

/**
 * @brief Advance read pointer by up to `len` bytes without copying.
 */
uint32_t audio_ring_drop(audio_ring_t *r, uint32_t len);

#ifdef __cplusplus
}
#endif
