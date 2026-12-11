/* SPDX-License-Identifier: GPL-3.0-only */
#include <string.h>
#include "esp_heap_caps.h"
#include "j2534_rx.h"
#include "rx_config.h"
#include "td_test.h"

/* A stored CAN frame of the longest kind: the 28-byte message header, the
 * 4-byte identifier and 8 data bytes. */
#define FRAME_BYTES 40u

void td_setup(void) { idf_stub_heap_reset(); }

void td_teardown(void) {
    /* Every test closes what it opens. */
    TEST_ASSERT_EQUAL_INT(0, idf_stub_heap_live);
}

static void put_frame(j2534_rx_ring_t *ring, uint32_t n) {
    uint8_t frame[FRAME_BYTES];

    memset(frame, (int)n, sizeof(frame));
    memcpy(frame, &n, sizeof(n));
    TEST_ASSERT_TRUE(j2534_rx_reserve(ring, FRAME_BYTES));
    j2534_rx_write(ring, 0, frame, 20);
    j2534_rx_write(ring, 20, frame + 20, FRAME_BYTES - 20);
    j2534_rx_commit(ring, FRAME_BYTES);
}

static void expect_frame(j2534_rx_ring_t *ring, uint32_t n) {
    uint8_t frame[FRAME_BYTES], want[FRAME_BYTES];

    memset(want, (int)n, sizeof(want));
    memcpy(want, &n, sizeof(n));
    j2534_rx_peek(ring, 0, frame, sizeof(frame));
    TEST_ASSERT_EQUAL_INT(0, memcmp(frame, want, sizeof(frame)));
    j2534_rx_consume(ring, FRAME_BYTES);
}

TEST(sizes_round_down_to_a_power_of_two_and_up_to_the_floor) {
    TEST_ASSERT_EQUAL_INT((long long)8192, j2534_rx_round(8192, 1));
    TEST_ASSERT_EQUAL_INT((long long)8192, j2534_rx_round(12000, 1));
    TEST_ASSERT_EQUAL_INT((long long)65536, j2534_rx_round(65536, 8192));
    TEST_ASSERT_EQUAL_INT((long long)8192, j2534_rx_round(100, 8192));
    TEST_ASSERT_EQUAL_INT((long long)1, j2534_rx_round(0, 1));
    /* A floor that is not a power of two rounds up to one. */
    TEST_ASSERT_EQUAL_INT((long long)16384, j2534_rx_round(1, 12288));
}

TEST(the_configured_defaults_hold_the_aim_of_800_worst_case_frames) {
    TEST_ASSERT_TRUE(J2534_RX_CAN_RING_BYTES >= 800u * FRAME_BYTES);
    TEST_ASSERT_TRUE(J2534_RX_CAN_RING_BYTES >= J2534_RX_RING_FLOOR_BYTES);
    TEST_ASSERT_EQUAL_INT((long long)0, J2534_RX_CAN_RING_BYTES &
                                            (J2534_RX_CAN_RING_BYTES - 1));
    TEST_ASSERT_EQUAL_INT((long long)0, J2534_RX_RING_FLOOR_BYTES &
                                            (J2534_RX_RING_FLOOR_BYTES - 1));
    TEST_ASSERT_EQUAL_INT((long long)8192, J2534_RX_RING_FLOOR_BYTES);
    TEST_ASSERT_TRUE(CAN_RX_QUEUE_LEN >= 256u);
}

TEST(a_ring_is_granted_what_it_asks_for_from_the_internal_heap) {
    j2534_rx_ring_t ring;

    TEST_ASSERT_TRUE(j2534_rx_open(&ring, 65536, 8192, 0));
    TEST_ASSERT_EQUAL_INT((long long)65536, ring.size);
    TEST_ASSERT_EQUAL_INT(1, idf_stub_heap_live);
    TEST_ASSERT_TRUE(idf_stub_heap_last_caps & MALLOC_CAP_INTERNAL);
    j2534_rx_close(&ring);
    TEST_ASSERT_EQUAL_INT((long long)0, ring.size);
}

TEST(a_short_heap_steps_the_ring_down_by_halves_to_what_fits) {
    j2534_rx_ring_t ring;

    idf_stub_heap_limit = 20000;
    TEST_ASSERT_TRUE(j2534_rx_open(&ring, 65536, 8192, 0));
    TEST_ASSERT_EQUAL_INT((long long)16384, ring.size);
    j2534_rx_close(&ring);

    idf_stub_heap_limit = 8192;
    TEST_ASSERT_TRUE(j2534_rx_open(&ring, 65536, 8192, 0));
    TEST_ASSERT_EQUAL_INT((long long)8192, ring.size);
    j2534_rx_close(&ring);
}

TEST(a_ring_above_the_floor_is_kept_only_if_the_reserve_stays_free_in_total) {
    j2534_rx_ring_t ring;

    /* 100000 free in all: 65536 would leave 34464, 32768 leaves 67232. */
    idf_stub_heap_free = 100000;
    TEST_ASSERT_TRUE(j2534_rx_open(&ring, 65536, 8192, 50000));
    TEST_ASSERT_EQUAL_INT((long long)32768, ring.size);
    TEST_ASSERT_EQUAL_INT(1, idf_stub_heap_live);
    j2534_rx_close(&ring);

    /* A reserve that fits leaves the full ask alone. */
    TEST_ASSERT_TRUE(j2534_rx_open(&ring, 65536, 8192, 30000));
    TEST_ASSERT_EQUAL_INT((long long)65536, ring.size);
    j2534_rx_close(&ring);
    TEST_ASSERT_EQUAL_INT(0, idf_stub_heap_live);
}

TEST(a_ring_must_leave_one_block_for_the_floor_ring_of_a_later_channel) {
    j2534_rx_ring_t ring;

    /* One 70000 block: 65536 would leave 4464, less than a floor ring. */
    idf_stub_heap_limit = 70000;
    TEST_ASSERT_TRUE(j2534_rx_open(&ring, 65536, 8192, 30000));
    TEST_ASSERT_EQUAL_INT((long long)32768, ring.size);
    j2534_rx_close(&ring);
}

TEST(a_largest_block_below_the_ring_plus_the_reserve_does_not_halve_the_ring) {
    j2534_rx_ring_t ring;

    /* The case seen on an adapter after one open and close: plenty free in
     * all, but the largest block is only 50000 because a small allocation sits
     * in the middle. The reserve is many small blocks, so it is judged in
     * total: 32768 still leaves 17232 in the block and 167232 in all. */
    idf_stub_heap_limit = 50000;
    idf_stub_heap_free = 200000;
    TEST_ASSERT_TRUE(j2534_rx_open(&ring, 32768, 8192, 41088));
    TEST_ASSERT_EQUAL_INT((long long)32768, ring.size);
    j2534_rx_close(&ring);
}

TEST(a_ring_that_fails_the_check_is_freed_before_the_next_try) {
    j2534_rx_ring_t ring;

    idf_stub_heap_free = 40000;
    TEST_ASSERT_TRUE(j2534_rx_open(&ring, 65536, 8192, 30000));
    TEST_ASSERT_EQUAL_INT((long long)8192, ring.size);
    /* Only the ring that was kept is outstanding. */
    TEST_ASSERT_EQUAL_INT(1, idf_stub_heap_live);
    TEST_ASSERT_EQUAL_INT((long long)8192, idf_stub_heap_used);
    j2534_rx_close(&ring);
    TEST_ASSERT_EQUAL_INT(0, idf_stub_heap_live);
}

TEST(the_floor_is_granted_even_when_it_breaks_the_reserve) {
    j2534_rx_ring_t ring;

    idf_stub_heap_limit = 9000;
    idf_stub_heap_free = 9000;
    TEST_ASSERT_TRUE(j2534_rx_open(&ring, 65536, 8192, 30000));
    TEST_ASSERT_EQUAL_INT((long long)8192, ring.size);
    j2534_rx_close(&ring);
}

TEST(a_heap_that_cannot_give_the_floor_fails_and_leaves_nothing) {
    j2534_rx_ring_t ring;

    idf_stub_heap_limit = 8191;
    TEST_ASSERT_FALSE(j2534_rx_open(&ring, 65536, 8192, 0));
    TEST_ASSERT_EQUAL_INT((long long)0, ring.size);
    TEST_ASSERT_NULL(ring.buf);
    TEST_ASSERT_EQUAL_INT(0, idf_stub_heap_live);
}

TEST(a_request_below_the_floor_is_given_the_floor) {
    j2534_rx_ring_t ring;

    TEST_ASSERT_TRUE(j2534_rx_open(&ring, 100, 8192, 0));
    TEST_ASSERT_EQUAL_INT((long long)8192, ring.size);
    j2534_rx_close(&ring);
}

TEST(messages_come_back_whole_and_in_order_across_the_wrap) {
    j2534_rx_ring_t ring;

    /* 256 bytes holds six 40-byte frames; walking past the end many times over
     * puts the wrap at every offset a frame can start. */
    TEST_ASSERT_TRUE(j2534_rx_open(&ring, 256, 256, 0));
    for (uint32_t n = 0; n < 200; n++) {
        put_frame(&ring, n);
        put_frame(&ring, n + 1000);
        expect_frame(&ring, n);
        expect_frame(&ring, n + 1000);
    }
    TEST_ASSERT_EQUAL_INT((long long)0, ring.used);
    TEST_ASSERT_EQUAL_INT((long long)0, ring.messages);
    j2534_rx_close(&ring);
}

TEST(a_full_ring_drops_the_message_and_the_next_one_stored_carries_the_mark) {
    j2534_rx_ring_t ring;

    TEST_ASSERT_TRUE(j2534_rx_open(&ring, 256, 256, 0));
    for (uint32_t n = 0; n < 6; n++)
        put_frame(&ring, n);
    TEST_ASSERT_FALSE(ring.overflow);
    TEST_ASSERT_FALSE(j2534_rx_reserve(&ring, FRAME_BYTES));
    TEST_ASSERT_TRUE(ring.overflow);
    TEST_ASSERT_EQUAL_INT((long long)1, ring.dropped);
    /* Room again: the mark is still there for the message stored next. */
    expect_frame(&ring, 0);
    TEST_ASSERT_TRUE(ring.overflow);
    put_frame(&ring, 7);
    TEST_ASSERT_FALSE(ring.overflow);
    j2534_rx_close(&ring);
}

TEST(a_loss_reported_by_the_bus_is_marked_and_counted_apart_from_drops) {
    j2534_rx_ring_t ring;

    TEST_ASSERT_TRUE(j2534_rx_open(&ring, 256, 256, 0));
    j2534_rx_mark_lost(&ring);
    TEST_ASSERT_TRUE(ring.overflow);
    TEST_ASSERT_EQUAL_INT((long long)1, ring.marked);
    TEST_ASSERT_EQUAL_INT((long long)0, ring.dropped);
    j2534_rx_close(&ring);
}

TEST(reset_empties_the_ring_and_keeps_the_counters) {
    j2534_rx_ring_t ring;

    TEST_ASSERT_TRUE(j2534_rx_open(&ring, 256, 256, 0));
    for (uint32_t n = 0; n < 6; n++)
        put_frame(&ring, n);
    j2534_rx_reserve(&ring, FRAME_BYTES);
    j2534_rx_reset(&ring);
    TEST_ASSERT_EQUAL_INT((long long)0, ring.used);
    TEST_ASSERT_EQUAL_INT((long long)0, ring.messages);
    TEST_ASSERT_FALSE(ring.overflow);
    TEST_ASSERT_EQUAL_INT((long long)6, ring.stored);
    TEST_ASSERT_EQUAL_INT((long long)1, ring.dropped);
    TEST_ASSERT_EQUAL_INT((long long)240, ring.high_water_bytes);
    TEST_ASSERT_EQUAL_INT((long long)6, ring.high_water_messages);
    j2534_rx_close(&ring);
}

TEST(opening_clears_the_counters_of_an_earlier_use) {
    j2534_rx_ring_t ring;

    TEST_ASSERT_TRUE(j2534_rx_open(&ring, 256, 256, 0));
    put_frame(&ring, 1);
    j2534_rx_close(&ring);
    TEST_ASSERT_TRUE(j2534_rx_open(&ring, 256, 256, 0));
    TEST_ASSERT_EQUAL_INT((long long)0, ring.stored);
    TEST_ASSERT_EQUAL_INT((long long)0, ring.high_water_bytes);
    j2534_rx_close(&ring);
}

TEST(the_default_can_ring_holds_800_worst_case_frames_and_reads_them_back) {
    j2534_rx_ring_t ring;

    TEST_ASSERT_TRUE(j2534_rx_open(&ring, J2534_RX_CAN_RING_BYTES,
                                   J2534_RX_RING_FLOOR_BYTES, 0));
    for (uint32_t n = 0; n < 800; n++)
        put_frame(&ring, n);
    TEST_ASSERT_FALSE(ring.overflow);
    TEST_ASSERT_EQUAL_INT((long long)800, ring.messages);
    for (uint32_t n = 0; n < 800; n++)
        expect_frame(&ring, n);
    TEST_ASSERT_EQUAL_INT((long long)0, ring.dropped);
    j2534_rx_close(&ring);
}

TEST(the_ring_drops_only_past_its_capacity) {
    j2534_rx_ring_t ring;
    uint32_t capacity = J2534_RX_CAN_RING_BYTES / FRAME_BYTES;

    TEST_ASSERT_TRUE(j2534_rx_open(&ring, J2534_RX_CAN_RING_BYTES,
                                   J2534_RX_RING_FLOOR_BYTES, 0));
    for (uint32_t n = 0; n < capacity; n++)
        put_frame(&ring, n);
    TEST_ASSERT_FALSE(j2534_rx_reserve(&ring, FRAME_BYTES));
    TEST_ASSERT_EQUAL_INT((long long)1, ring.dropped);
    for (uint32_t n = 0; n < capacity; n++)
        expect_frame(&ring, n);
    j2534_rx_close(&ring);
}

TEST(a_message_with_no_data_stores_without_touching_the_ring) {
    j2534_rx_ring_t ring;
    uint8_t header[28] = {1, 2, 3};
    uint8_t back[28];

    TEST_ASSERT_TRUE(j2534_rx_open(&ring, 256, 256, 0));
    TEST_ASSERT_TRUE(j2534_rx_reserve(&ring, sizeof(header)));
    j2534_rx_write(&ring, 0, header, sizeof(header));
    j2534_rx_write(&ring, sizeof(header), NULL, 0);
    j2534_rx_commit(&ring, sizeof(header));
    j2534_rx_peek(&ring, sizeof(header), back, 0);
    j2534_rx_peek(&ring, 0, back, sizeof(back));
    TEST_ASSERT_EQUAL_INT(0, memcmp(header, back, sizeof(back)));
    j2534_rx_close(&ring);
}
