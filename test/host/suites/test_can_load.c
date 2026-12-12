/* SPDX-License-Identifier: GPL-3.0-only */
/**
 * @file test_can_load.c
 * @brief The `can load` generator's arithmetic, off target.
 *
 * The wire lengths below were worked out independently with a bit-string
 * model of ISO 11898-1 (CRC by polynomial long division, stuffing over SOF to
 * the end of the CRC), so this checks the firmware's shift register against
 * the standard rather than against itself.
 */

#include <string.h>

#include "can_load.h"
#include "td_test.h"

static struct can_frame frame(uint32_t id, const uint8_t *data, uint8_t dlc) {
    struct can_frame f = {.id = id, .dlc = dlc};

    if (data)
        memcpy(f.data, data, dlc > 8 ? 8 : dlc);
    return f;
}

TEST(an_all_dominant_frame_is_stuffed_every_fifth_bit) {
    /* 34 dominant bits from SOF through a CRC of zero: six stuff bits, then
     * the 13 bit tail. Countable by hand. */
    struct can_frame f = frame(0, NULL, 0);

    TEST_ASSERT_EQUAL_INT(53, can_frame_wire_bits(&f));
}

TEST(generated_payloads_match_the_reference_model) {
    static const struct {
        uint32_t id;
        uint32_t counter;
        unsigned bits;
    } cases[] = {
        {0x123, 0, 124},
        {0x123, 1, 123},
        {0x123, 0x12345678u, 114},
        {CAN_EFF_FLAG | 0x18DAF110u, 7, 145},
    };

    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
        uint8_t data[8];
        struct can_frame f;

        can_load_payload(cases[i].counter, data);
        f = frame(cases[i].id, data, 8);
        TEST_ASSERT_EQUAL_INT(cases[i].bits, can_frame_wire_bits(&f));
    }
}

TEST(fixed_payloads_match_the_reference_model) {
    static const uint8_t ones[8] = {0xff, 0xff, 0xff, 0xff,
                                    0xff, 0xff, 0xff, 0xff};
    static const uint8_t alternating[8] = {0x55, 0x55, 0x55, 0x55,
                                           0x55, 0x55, 0x55, 0x55};
    struct can_frame a = frame(0x7ff, ones, 8);
    struct can_frame b = frame(0x555, alternating, 8);

    TEST_ASSERT_EQUAL_INT(126, can_frame_wire_bits(&a));
    /* Nothing to stuff: the 111 bit floor of an 8 byte frame plus one. */
    TEST_ASSERT_EQUAL_INT(112, can_frame_wire_bits(&b));
}

TEST(a_remote_frame_sends_no_data_whatever_its_dlc) {
    struct can_frame data = frame(0x123, NULL, 0);
    struct can_frame remote = frame(CAN_RTR_FLAG | 0x123, NULL, 0);

    /* Same length to within the one RTR bit and the stuffing it moves. */
    unsigned d = can_frame_wire_bits(&data);
    unsigned r = can_frame_wire_bits(&remote);
    TEST_ASSERT(r + 3 >= d && r <= d + 3);

    remote.dlc = 8;
    TEST_ASSERT(can_frame_wire_bits(&remote) < 70);
}

TEST(the_payload_is_the_counter_then_its_complement) {
    uint8_t data[8];
    static const uint8_t want[8] = {0x12, 0x34, 0x56, 0x78,
                                    0xed, 0xcb, 0xa9, 0x87};

    can_load_payload(0x12345678u, data);
    TEST_ASSERT_EQUAL_MEM(want, data, 8);
}

TEST(pacing_spreads_the_bits_over_the_asked_share_of_time) {
    /* 500 kbit/s is 2 us a bit: 1000 bits fill 2 ms at 100%, 4 ms at 50%. */
    TEST_ASSERT_EQUAL_INT(2000, can_load_due_us(1000, 500000, 100));
    TEST_ASSERT_EQUAL_INT(4000, can_load_due_us(1000, 500000, 50));
    TEST_ASSERT_EQUAL_INT(0, can_load_due_us(0, 500000, 90));
    /* An hour at 500 kbit/s does not overflow. */
    TEST_ASSERT_EQUAL_INT(3600000000ull,
                          can_load_due_us(1800000000ull, 500000, 100));
}

TEST(achieved_load_is_reported_in_tenths_of_a_percent) {
    TEST_ASSERT_EQUAL_INT(1000, can_load_permille(1000, 2000, 500000));
    TEST_ASSERT_EQUAL_INT(600, can_load_permille(300000, 1000000, 500000));
    TEST_ASSERT_EQUAL_INT(0, can_load_permille(1000, 0, 500000));
    TEST_ASSERT_EQUAL_INT(
        900, can_load_permille(1620000000ull, 3600000000ull, 500000));
}
