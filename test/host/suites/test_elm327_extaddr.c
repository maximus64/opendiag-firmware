/* SPDX-License-Identifier: GPL-3.0-only */
/**
 * @file test_elm327_extaddr.c
 * @brief CAN extended addressing, AT CEA hh and AT CER hh (ELM327DSL p.14-15).
 *
 * With AT CEA hh the ELM327 puts hh in front of every CAN frame it sends, and
 * accepts only replies whose first byte is the receive address: the tester
 * address F1 unless AT CER changed it. AT CEA turns the feature off and
 * restores the receive address, and so do AT D, AT Z and AT WS.
 */

#include "elm327_harness.h"

#define SEARCHING "SEARCHING...\r"

/* A reply from the tester address: the first byte is F1, then a mode 01 PID 00
 * answer with a single-frame length of six. */
static const uint8_t addressed_reply[8] = {0xF1, 0x06, 0x41, 0x00,
                                           0xBE, 0x3F, 0xB8, 0x13};

/* The same answer with no address byte: the PCI is first. */
static const uint8_t plain_reply[8] = {0x06, 0x41, 0x00, 0xBE,
                                       0x3F, 0xB8, 0x13, 0x00};

/** Echo off, protocol 6 (CAN 11 bit 500k), header 7E0, then one CEA command. */
static void cea_setup(const char *cea_cmd) {
    elm_echo_off();
    elm_ok("ATSP6\r");
    elm_ok("ATSH7E0\r");
    if (cea_cmd) {
        elm_ok(cea_cmd);
    }
}

/** The frame the adapter sent last. */
static const struct can_frame *last_sent(void) {
    return fake_can_sent(fake_can_sent_count() - 1);
}

TEST(a_formatted_request_starts_with_the_address_byte) {
    cea_setup("ATCEA12\r");

    elm_ask("0100\r");

    /* 12 is the address; 02 is the single-frame PCI for two bytes; then 01 00.
     */
    const struct can_frame *f = last_sent();
    TEST_ASSERT_EQUAL_INT(0x12, f->data[0]);
    TEST_ASSERT_EQUAL_INT(0x02, f->data[1]);
    TEST_ASSERT_EQUAL_INT(0x01, f->data[2]);
    TEST_ASSERT_EQUAL_INT(0x00, f->data[3]);
}

TEST(a_raw_request_starts_with_the_address_byte) {
    cea_setup("ATCEA12\r");
    elm_ok("ATCAF0\r");

    elm_ask("0100\r");

    /* With formatting off the client's bytes go out as given, after the
     * address. */
    const struct can_frame *f = last_sent();
    TEST_ASSERT_EQUAL_INT(0x12, f->data[0]);
    TEST_ASSERT_EQUAL_INT(0x01, f->data[1]);
    TEST_ASSERT_EQUAL_INT(0x00, f->data[2]);
}

TEST(without_cea_the_request_has_no_address_byte) {
    cea_setup(NULL);

    elm_ask("0100\r");

    TEST_ASSERT_EQUAL_INT(0x02, last_sent()->data[0]);
}

TEST(a_raw_client_gets_the_ecu_flow_control_under_cea) {
    cea_setup("ATCEA12\r");
    elm_ok("ATCAF0\r");
    elm_ok("ATH1\r");

    /* The client's own first frame, raw: with the address the adapter sends 12
     * 10 14 49 02 01 31 44. The ECU's flow control is F1 30 ..., so the PCI is
     * the second byte, and it has to be found there, not in the first. */
    static const uint8_t flow_control[8] = {0xF1, 0x30, 0x00, 0x00,
                                            0x00, 0x00, 0x00, 0x00};
    fake_can_stage_response(0x7E8, 8, flow_control, 5);

    TEST_ASSERT_EQUAL_STRING("7E8 F1 30 00 00 00 00 00 00 \r" ELM_PROMPT,
                             elm_ask("10144902013144\r"));
}

TEST(a_reply_from_the_tester_address_is_accepted_under_cea) {
    cea_setup("ATCEA12\r");
    fake_can_stage_response(0x7E8, 8, addressed_reply, 5);

    TEST_ASSERT_EQUAL_STRING("41 00 BE 3F B8 13 \r" ELM_PROMPT,
                             elm_ask("0100\r"));
}

TEST(a_reply_from_another_address_is_ignored_under_cea) {
    cea_setup("ATCEA12\r");
    static const uint8_t other[8] = {0x10, 0x06, 0x41, 0x00,
                                     0xBE, 0x3F, 0xB8, 0x13};
    fake_can_stage_response(0x7E8, 8, other, 5);

    TEST_ASSERT_EQUAL_STRING("NO DATA\r" ELM_PROMPT, elm_ask("0100\r"));
}

TEST(a_reply_without_an_address_byte_is_ignored_under_cea) {
    cea_setup("ATCEA12\r");
    fake_can_stage_response(0x7E8, 8, plain_reply, 5);

    TEST_ASSERT_EQUAL_STRING("NO DATA\r" ELM_PROMPT, elm_ask("0100\r"));
}

TEST(cer_chooses_the_receive_address) {
    cea_setup("ATCEA12\r");
    elm_ok("ATCERF2\r");

    static const uint8_t from_f1[8] = {0xF1, 0x06, 0x41, 0x00,
                                       0xBE, 0x3F, 0xB8, 0x13};
    static const uint8_t from_f2[8] = {0xF2, 0x06, 0x41, 0x00,
                                       0xBE, 0x3F, 0xB8, 0x13};

    /* The tester address is no longer the one a reply must carry. */
    fake_can_stage_response(0x7E8, 8, from_f1, 5);
    TEST_ASSERT_EQUAL_STRING("NO DATA\r" ELM_PROMPT, elm_ask("0100\r"));

    fake_can_stage_response(0x7E8, 8, from_f2, 5);
    TEST_ASSERT_EQUAL_STRING("41 00 BE 3F B8 13 \r" ELM_PROMPT,
                             elm_ask("0100\r"));
}

TEST(at_cea_turns_the_address_off_and_restores_the_receive_address) {
    cea_setup("ATCEA12\r");
    elm_ok("ATCERF2\r");
    elm_ok("ATCEA\r");

    elm_ask("0100\r");
    TEST_ASSERT_EQUAL_INT(0x02, last_sent()->data[0]);

    /* With extended addressing off, nothing is filtered on the first byte. */
    fake_can_stage_response(0x7E8, 8, plain_reply, 5);
    TEST_ASSERT_EQUAL_STRING("41 00 BE 3F B8 13 \r" ELM_PROMPT,
                             elm_ask("0100\r"));
}

TEST(a_reset_ends_extended_addressing) {
    cea_setup("ATCEA12\r");

    /* AT D restores the defaults and turns echo back on. */
    elm_ask("ATD\r");
    elm_echo_off();
    elm_ok("ATSP6\r");
    elm_ok("ATSH7E0\r");

    elm_ask("0100\r");
    TEST_ASSERT_EQUAL_INT(0x02, last_sent()->data[0]);
}

/*
 * Headers on shows the address byte in the raw view. p.14 says H1 makes the
 * received bytes "appear much like in the CAF0 mode", and a vendor example
 * shows "610 F1 06 62 ..." with F1 after the header. That example is one
 * ScanDoc guide, which contradicts itself about F1, so this pins our reading
 * of p.14 and is not checked against a capture.
 */
TEST(headers_on_show_the_address_byte_in_the_raw_view) {
    cea_setup("ATCEA12\r");
    elm_ok("ATH1\r");
    fake_can_stage_response(0x7E8, 8, addressed_reply, 5);

    /* The raw view keeps every byte, as CAF0 does (p.14). */
    TEST_ASSERT_EQUAL_STRING("7E8 F1 06 41 00 BE 3F B8 13 \r" ELM_PROMPT,
                             elm_ask("0100\r"));
}

TEST(an_address_that_is_not_two_hex_digits_is_refused) {
    elm_echo_off();

    TEST_ASSERT_EQUAL_STRING("?\r" ELM_PROMPT, elm_ask("ATCEA1\r"));
    TEST_ASSERT_EQUAL_STRING("?\r" ELM_PROMPT, elm_ask("ATCEAZZ\r"));
    TEST_ASSERT_EQUAL_STRING("?\r" ELM_PROMPT, elm_ask("ATCER1\r"));
    TEST_ASSERT_EQUAL_STRING("?\r" ELM_PROMPT, elm_ask("ATCERGG\r"));
}
