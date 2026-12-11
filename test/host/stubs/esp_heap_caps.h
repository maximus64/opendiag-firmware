/* SPDX-License-Identifier: GPL-3.0-only */
/**
 * @file esp_heap_caps.h
 * @brief Host stand-in for the ESP-IDF capability-aware allocator.
 *
 * The host has one kind of memory, so the capability flags are inert except
 * that heap_caps_malloc() records the last set it was given. A suite can make
 * a large request fail by lowering idf_stub_heap_limit, which is how the ring
 * fallback is exercised.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#define MALLOC_CAP_DEFAULT (1 << 12)
#define MALLOC_CAP_8BIT (1 << 2)
#define MALLOC_CAP_SPIRAM (1 << 10)
#define MALLOC_CAP_INTERNAL (1 << 11)

/** The largest request heap_caps_malloc() grants; larger ones return NULL. */
extern size_t idf_stub_heap_limit;
/** The free internal heap in total before anything is allocated; what
 *  heap_caps_get_free_size() reports is this less the bytes outstanding. */
extern size_t idf_stub_heap_free;
/** Bytes granted and not yet freed. */
extern size_t idf_stub_heap_used;
/** Requests granted and not yet freed. */
extern int idf_stub_heap_live;
/** The capabilities of the last heap_caps_malloc() call. */
extern uint32_t idf_stub_heap_last_caps;

void *heap_caps_malloc(size_t size, uint32_t caps);
void heap_caps_free(void *ptr);
/** The largest block now: idf_stub_heap_limit, one block, less the bytes
 *  outstanding. */
size_t heap_caps_get_largest_free_block(uint32_t caps);
size_t heap_caps_get_free_size(uint32_t caps);

/** Put the stub back to an unlimited heap with nothing outstanding. */
void idf_stub_heap_reset(void);
