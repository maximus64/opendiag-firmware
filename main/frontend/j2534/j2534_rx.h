/* SPDX-License-Identifier: GPL-3.0-only */
/**
 * @file j2534_rx.h
 * @brief One channel's receive ring: whole messages in a byte ring.
 *
 * Each J2534 channel owns one ring and nothing else touches it, so a channel
 * that falls behind loses its own messages and no other channel's. The ring
 * keeps its own overflow state: a message that does not fit is dropped and
 * remembered, and the next one stored carries the mark to the host.
 *
 * The ring size is a power of two. A position wraps with a mask, and a
 * request that cannot be satisfied is halved until it can (down to a floor),
 * so a tight heap costs buffering rather than the connection.
 *
 * Not thread safe: every call runs on the VIF link task, like the rest of the
 * J2534 core. The one exception is the shell's `rxstat`
 * (j2534_print_rx_stat()), which reads the size, fill and counters from the
 * shell task without a lock. It only reads plain words and never the buffer,
 * so the worst it can show is a value a moment stale or a channel caught
 * mid-open or mid-close; that is acceptable for a diagnostic.
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct {
    uint8_t *buf;
    size_t size; /* 0 until opened; a power of two after */
    size_t head; /* offset of the oldest stored byte */
    size_t used; /* stored bytes */
    size_t messages;
    /* Something was lost since the host was last told: a message this ring
     * dropped, or frames the bus reported lost before it. */
    bool overflow;
    /* What the mark stands for, counted since the host was last told. */
    uint32_t overflow_drops; /* messages this ring dropped */
    uint32_t overflow_marks; /* times the bus reported frames lost */

    /* Counters. They survive reset() and are cleared by open(). */
    size_t high_water_bytes;
    size_t high_water_messages;
    uint32_t stored;  /* messages stored */
    uint32_t dropped; /* messages dropped for want of room */
    uint32_t marked;  /* times the bus reported frames lost before the ring */
} j2534_rx_ring_t;

/**
 * Where ring memory comes from: the one place that knows which heap serves it.
 * Today the internal heap; a ring for a deep capture could be given PSRAM here
 * (the link task, not an interrupt, is the only writer, so it may be slower
 * memory). Returns NULL when @p bytes cannot be had.
 */
uint8_t *j2534_rx_alloc(size_t bytes);
void j2534_rx_free(uint8_t *buf);

/**
 * Round @p bytes down to a power of two, and up to @p floor.
 */
size_t j2534_rx_round(size_t bytes, size_t floor);

/**
 * Open @p ring with @p preferred bytes, halving until the allocation succeeds
 * or @p floor is reached (both rounded to powers of two). The size granted is
 * `ring->size`. Returns false, leaving the ring closed, when even @p floor
 * cannot be allocated.
 */
bool j2534_rx_open(j2534_rx_ring_t *ring, size_t preferred, size_t floor);

/** Release the memory and zero the ring, counters included. */
void j2534_rx_close(j2534_rx_ring_t *ring);

/** Discard every stored message and the overflow mark. Counters stay. */
void j2534_rx_reset(j2534_rx_ring_t *ring);

/** Clear the overflow mark and the counts behind it, once the host has been
 *  told. */
void j2534_rx_clear_overflow(j2534_rx_ring_t *ring);

/** Whether a message of @p total bytes fits. A message that does not is counted
 *  as dropped and sets the overflow mark. */
bool j2534_rx_reserve(j2534_rx_ring_t *ring, size_t total);

/** Write @p len bytes at @p offset past the end of the stored bytes. The room
 *  must have been reserved. */
void j2534_rx_write(j2534_rx_ring_t *ring, size_t offset, const void *src,
                    size_t len);

/** The message is complete: it now counts as stored, and the overflow mark is
 *  cleared (the message just stored carried it). */
void j2534_rx_commit(j2534_rx_ring_t *ring, size_t total);

/** Copy @p len bytes from @p offset past the oldest stored byte. */
void j2534_rx_peek(const j2534_rx_ring_t *ring, size_t offset, void *dst,
                   size_t len);

/** Drop the oldest message, which is @p total bytes. */
void j2534_rx_consume(j2534_rx_ring_t *ring, size_t total);

/** The bus reported frames lost ahead of this ring. The next message stored
 *  carries the mark. */
void j2534_rx_mark_lost(j2534_rx_ring_t *ring);
