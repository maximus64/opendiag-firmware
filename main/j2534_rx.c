/* SPDX-License-Identifier: GPL-3.0-only */
#include "j2534_rx.h"
#include <string.h>
#include "esp_heap_caps.h"
#include "rx_config.h"

/* The internal heap. Change the capability here, and only here, to put the
 * ring elsewhere (MALLOC_CAP_SPIRAM for a deep capture): it is read and written
 * by the link task alone. The interrupt queue is a different buffer and must
 * stay internal. */
#define RX_RING_CAPS (MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)

uint8_t *j2534_rx_alloc(size_t bytes) {
    return heap_caps_malloc(bytes, RX_RING_CAPS);
}

void j2534_rx_free(uint8_t *buf) { heap_caps_free(buf); }

/* Whether, with a ring just allocated, the heap still holds @p reserve in total
 * and, if anything is to be kept, one block of at least @p block. The reserve
 * is what later channels and the BLE stack allocate, and those are many small
 * blocks, so it is judged against the heap as a whole; asking one block to hold
 * it would turn a single stray allocation in the middle of the heap into a
 * smaller ring on every later connect. @p block is the largest single buffer a
 * later channel needs. Measured after the allocation because that is when the
 * heap's real layout is known. */
static bool heap_keeps(size_t reserve, size_t block) {
    if (!reserve)
        return true;
    return heap_caps_get_free_size(RX_RING_CAPS) >= reserve &&
           heap_caps_get_largest_free_block(RX_RING_CAPS) >= block;
}

size_t j2534_rx_round(size_t bytes, size_t floor) {
    size_t size = 1;

    while (size <= bytes / 2)
        size *= 2;
    if (size < floor)
        size = floor;
    /* A floor that is not a power of two rounds up to one. */
    while (size & (size - 1))
        size += size & -size;
    return size;
}

bool j2534_rx_open(j2534_rx_ring_t *ring, size_t preferred, size_t floor,
                   size_t reserve) {
    size_t lowest = j2534_rx_round(floor, 1);
    size_t size = j2534_rx_round(preferred, lowest);

    memset(ring, 0, sizeof(*ring));
    for (;;) {
        ring->buf = j2534_rx_alloc(size);
        if (ring->buf) {
            /* The floor is exempt from the reserve: a channel that cannot have
             * it cannot connect at all, while a larger ring only buys
             * buffering. */
            if (size <= lowest || heap_keeps(reserve, lowest)) {
                ring->size = size;
                return true;
            }
            j2534_rx_free(ring->buf);
            ring->buf = NULL;
        }
        if (size <= lowest)
            return false;
        size /= 2;
    }
}

void j2534_rx_close(j2534_rx_ring_t *ring) {
    j2534_rx_free(ring->buf);
    memset(ring, 0, sizeof(*ring));
}

void j2534_rx_reset(j2534_rx_ring_t *ring) {
    ring->head = 0;
    ring->used = 0;
    ring->messages = 0;
    ring->overflow = false;
}

bool j2534_rx_reserve(j2534_rx_ring_t *ring, size_t total) {
    if (total <= ring->size - ring->used)
        return true;
    ring->overflow = true;
    ring->dropped++;
    return false;
}

/* Where @p offset bytes past the oldest stored byte lands, and how many of @p
 * len bytes fit before the end of the buffer. A copy is at most two pieces: up
 * to the end, then from the start. */
static size_t ring_position(const j2534_rx_ring_t *ring, size_t offset,
                            size_t len, size_t *first) {
    size_t pos = (ring->head + offset) & (ring->size - 1);

    *first = ring->size - pos < len ? ring->size - pos : len;
    return pos;
}

void j2534_rx_write(j2534_rx_ring_t *ring, size_t offset, const void *src,
                    size_t len) {
    size_t first;
    size_t pos = ring_position(ring, ring->used + offset, len, &first);

    if (!len)
        return;
    memcpy(ring->buf + pos, src, first);
    memcpy(ring->buf, (const uint8_t *)src + first, len - first);
}

void j2534_rx_commit(j2534_rx_ring_t *ring, size_t total) {
    ring->used += total;
    ring->messages++;
    ring->stored++;
    ring->overflow = false;
    if (ring->used > ring->high_water_bytes)
        ring->high_water_bytes = ring->used;
    if (ring->messages > ring->high_water_messages)
        ring->high_water_messages = ring->messages;
}

void j2534_rx_peek(const j2534_rx_ring_t *ring, size_t offset, void *dst,
                   size_t len) {
    size_t first;
    size_t pos = ring_position(ring, offset, len, &first);

    if (!len)
        return;
    memcpy(dst, ring->buf + pos, first);
    memcpy((uint8_t *)dst + first, ring->buf, len - first);
}

void j2534_rx_consume(j2534_rx_ring_t *ring, size_t total) {
    ring->head = (ring->head + total) & (ring->size - 1);
    ring->used -= total;
    ring->messages--;
}

void j2534_rx_mark_lost(j2534_rx_ring_t *ring) {
    ring->overflow = true;
    ring->marked++;
}
