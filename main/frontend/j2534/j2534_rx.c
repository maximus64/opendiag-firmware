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

bool j2534_rx_open(j2534_rx_ring_t *ring, size_t preferred, size_t floor) {
    size_t lowest = j2534_rx_round(floor, 1);
    size_t size = j2534_rx_round(preferred, lowest);

    memset(ring, 0, sizeof(*ring));
    for (;;) {
        ring->buf = j2534_rx_alloc(size);
        if (ring->buf) {
            ring->size = size;
            return true;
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
    ring->overflow_drops = 0;
}

uint32_t j2534_rx_take_overflow(j2534_rx_ring_t *ring) {
    uint32_t lost = ring->overflow_drops;

    ring->overflow = false;
    ring->overflow_drops = 0;
    return lost;
}

bool j2534_rx_reserve(j2534_rx_ring_t *ring, size_t total) {
    if (total <= ring->size - ring->used)
        return true;
    ring->overflow = true;
    ring->overflow_drops++;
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
    ring->overflow_drops = 0;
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
