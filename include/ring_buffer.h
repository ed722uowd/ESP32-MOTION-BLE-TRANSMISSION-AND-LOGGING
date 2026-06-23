#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "types.h"
#include "config.h"

static_assert((RING_BUFFER_SIZE & (RING_BUFFER_SIZE - 1)) == 0,
              "RING_BUFFER_SIZE must be a power of two");

typedef struct {
    ImuSample_t buf[RING_BUFFER_SIZE];
    volatile uint32_t head;      // written by producer only
    volatile uint32_t tail;      // written by consumer only
    volatile uint32_t dropped;   // total samples overwritten (stats)
} RingBuffer_t;

// ── Initialise ────────────────────────────────────────────────────────────────
static inline void rb_init(RingBuffer_t *rb)
{
    rb->head    = 0;
    rb->tail    = 0;
    rb->dropped = 0;
}

// ── Helper: number of items currently in the buffer ──────────────────────────
static inline uint32_t rb_count(const RingBuffer_t *rb)
{
    return rb->head - rb->tail;   // wraps correctly for unsigned subtraction
}

// ── Helper: is buffer full? ───────────────────────────────────────────────────
static inline bool rb_full(const RingBuffer_t *rb)
{
    return rb_count(rb) >= RING_BUFFER_SIZE;
}

// ── Helper: is buffer empty? ──────────────────────────────────────────────────
static inline bool rb_empty(const RingBuffer_t *rb)
{
    return rb->head == rb->tail;
}

// ── Push (producer, ISR-safe) ─────────────────────────────────────────────────
// Returns true if written without dropping, false if a sample was overwritten.
static inline bool rb_push(RingBuffer_t *rb, const ImuSample_t *sample)
{
    bool dropped = false;
    if (rb_full(rb)) {
        // Explicitly advance tail to discard oldest sample.
        rb->tail++;
        rb->dropped++;
        dropped = true;
    }
    rb->buf[rb->head & RING_BUFFER_MASK] = *sample;
    __sync_synchronize();   // store-release: sample visible before head bump
    rb->head++;
    return !dropped;
}

// ── Pop (consumer) ────────────────────────────────────────────────────────────
// Returns true and fills *out if data available; false if empty.
static inline bool rb_pop(RingBuffer_t *rb, ImuSample_t *out)
{
    if (rb_empty(rb)) return false;
    __sync_synchronize();   // load-acquire: head visible before reading buf
    *out = rb->buf[rb->tail & RING_BUFFER_MASK];
    rb->tail++;
    return true;
}

// ── Peek without consuming ────────────────────────────────────────────────────
static inline bool rb_peek(const RingBuffer_t *rb, ImuSample_t *out)
{
    if (rb_empty(rb)) return false;
    __sync_synchronize();
    *out = rb->buf[rb->tail & RING_BUFFER_MASK];
    return true;
}

/*
// ── Drain: pop up to n samples into a flat array; returns count popped ────────
static inline uint32_t rb_drain(RingBuffer_t *rb, ImuSample_t *dst, uint32_t n)
{
    uint32_t i = 0;
    while (i < n && rb_pop(rb, &dst[i])) i++;
    return i;
}
*/