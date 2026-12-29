/* SPDX-License-Identifier: GPL-3.0-only */
/**
 * @file test_elm327_can_signal.c
 * @brief The search's send rule, ELM327DSL p.65 with the PP 28 bits of p.76.
 *
 * Every row is a case the datasheet states in words: the bus is quiet, it
 * carries 500 or 250 kbit/s, or it carries something else; the setting is 500,
 * 250 or another rate; PP 28 requires or ignores each match. These are checked
 * against the table, not against the code's own reading of it.
 */

#include "elm327_can_signal.h"
#include "td_test.h"

#define RATE_500K 500000u
#define RATE_250K 250000u
#define RATE_125K 125000u
#define RATE_50K 50000u

/* The default: every match required, and a quiet bus allowed. */
#define PP28_DEFAULT 0xFF

TEST(a_quiet_bus_is_sent_to_when_pp28_allows_it_by_default) {
    TEST_ASSERT_TRUE(elm327_can_signal_send_ok(ELM327_CAN_SIGNAL_QUIET,
                                               RATE_500K, PP28_DEFAULT));
    TEST_ASSERT_TRUE(elm327_can_signal_send_ok(ELM327_CAN_SIGNAL_QUIET,
                                               RATE_250K, PP28_DEFAULT));
}

TEST(a_quiet_bus_is_refused_when_pp28_bit0_is_clear) {
    TEST_ASSERT_FALSE(elm327_can_signal_send_ok(
        ELM327_CAN_SIGNAL_QUIET, RATE_500K, PP28_DEFAULT & ~1u));
}

TEST(a_500k_signal_is_sent_to_at_500k_by_default) {
    TEST_ASSERT_TRUE(elm327_can_signal_send_ok(ELM327_CAN_SIGNAL_500K,
                                               RATE_500K, PP28_DEFAULT));
}

TEST(a_500k_signal_is_refused_at_250k_while_bit7_requires_the_match) {
    TEST_ASSERT_FALSE(elm327_can_signal_send_ok(ELM327_CAN_SIGNAL_500K,
                                                RATE_250K, PP28_DEFAULT));
}

TEST(a_500k_signal_is_sent_at_250k_once_bit7_ignores_the_match) {
    TEST_ASSERT_TRUE(elm327_can_signal_send_ok(
        ELM327_CAN_SIGNAL_500K, RATE_250K, PP28_DEFAULT & ~(1u << 7)));
}

TEST(a_250k_signal_is_sent_to_at_250k_by_default) {
    TEST_ASSERT_TRUE(elm327_can_signal_send_ok(ELM327_CAN_SIGNAL_250K,
                                               RATE_250K, PP28_DEFAULT));
}

TEST(a_250k_signal_is_refused_at_500k_while_bit6_requires_the_match) {
    TEST_ASSERT_FALSE(elm327_can_signal_send_ok(ELM327_CAN_SIGNAL_250K,
                                                RATE_500K, PP28_DEFAULT));
}

TEST(a_250k_signal_is_sent_at_500k_once_bit6_ignores_the_match) {
    TEST_ASSERT_TRUE(elm327_can_signal_send_ok(
        ELM327_CAN_SIGNAL_250K, RATE_500K, PP28_DEFAULT & ~(1u << 6)));
}

TEST(bit7_and_bit6_do_not_govern_each_other) {
    /* Clearing the 250k match must not open a 500k signal to a 250k setting,
     * and the other way round. */
    TEST_ASSERT_FALSE(elm327_can_signal_send_ok(
        ELM327_CAN_SIGNAL_500K, RATE_250K, PP28_DEFAULT & ~(1u << 6)));
    TEST_ASSERT_FALSE(elm327_can_signal_send_ok(
        ELM327_CAN_SIGNAL_250K, RATE_500K, PP28_DEFAULT & ~(1u << 7)));
}

TEST(a_signal_at_another_rate_is_refused_for_a_standard_setting) {
    TEST_ASSERT_FALSE(elm327_can_signal_send_ok(ELM327_CAN_SIGNAL_OTHER,
                                                RATE_500K, PP28_DEFAULT));
    TEST_ASSERT_FALSE(elm327_can_signal_send_ok(ELM327_CAN_SIGNAL_OTHER,
                                                RATE_250K, PP28_DEFAULT));
    /* The match bits say nothing about a rate they do not name. */
    TEST_ASSERT_FALSE(elm327_can_signal_send_ok(ELM327_CAN_SIGNAL_OTHER,
                                                RATE_500K, 0));
}

TEST(a_signal_at_another_rate_is_sent_for_a_non_standard_setting) {
    TEST_ASSERT_TRUE(elm327_can_signal_send_ok(ELM327_CAN_SIGNAL_OTHER,
                                               RATE_125K, PP28_DEFAULT));
    TEST_ASSERT_TRUE(elm327_can_signal_send_ok(ELM327_CAN_SIGNAL_OTHER,
                                               RATE_50K, PP28_DEFAULT));
}

TEST(a_standard_signal_is_refused_for_a_non_standard_setting_while_required) {
    TEST_ASSERT_FALSE(elm327_can_signal_send_ok(ELM327_CAN_SIGNAL_500K,
                                                RATE_125K, PP28_DEFAULT));
    TEST_ASSERT_FALSE(elm327_can_signal_send_ok(ELM327_CAN_SIGNAL_250K,
                                                RATE_50K, PP28_DEFAULT));
    TEST_ASSERT_TRUE(elm327_can_signal_send_ok(
        ELM327_CAN_SIGNAL_500K, RATE_125K, PP28_DEFAULT & ~(1u << 7)));
}
