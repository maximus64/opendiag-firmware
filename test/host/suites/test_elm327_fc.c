/* SPDX-License-Identifier: GPL-3.0-only */
/**
 * @file test_elm327_fc.c
 * @brief AT CFC0/CFC1 and AT FC SM/SH/SD (ELM327DSL p.14, pp.62-63).
 *
 * The adapter answers a first frame with a flow control frame, and these
 * commands change that reply: CFC0 stops it, and FC SM 1 or 2 send the bytes
 * the user set with FC SD (mode 1 also takes its ID from FC SH). The ID the
 * reply goes to follows the first frame, so the 7E8 reply in these tests is
 * answered on 7E0.
 */

#include "elm327_harness.h"

/* First frame of a 20 byte message, sent from 7E8 to a 7E0 request. */
static const uint8_t first_frame[8] = {0x10, 0x14, 0x49, 0x02,
                                       0x01, 0x31, 0x44, 0x34};

/** Echo off, protocol 6 (CAN 11 bit 500k), header 7E0. */
static void fc_setup(void) {
    elm_echo_off();
    elm_ok("ATSP6\r");
    elm_ok("ATSH7E0\r");
}

/** The frame the adapter sent last. */
static const struct can_frame *last_sent(void) {
    return fake_can_sent(fake_can_sent_count() - 1);
}

/** Ask for PID 00 with the first frame staged as the reply. */
static const char *ask_with_first_frame(void) {
    fake_can_stage_response(0x7E8, 8, first_frame, 5);
    return elm_ask("0100\r");
}

TEST(a_first_frame_gets_a_default_flow_control_reply) {
    fc_setup();

    ask_with_first_frame();

    /* Default CFC1 and mode 0: the adapter's CTS, on the ID the frame came
     * from less 8 (p.14: the reply is built from the first frame). */
    const struct can_frame *f = last_sent();
    TEST_ASSERT_EQUAL_INT(0x7E0, f->id);
    TEST_ASSERT_EQUAL_INT(0x30, f->data[0]);
    TEST_ASSERT_EQUAL_INT(0x00, f->data[1]);
    TEST_ASSERT_EQUAL_INT(0x00, f->data[2]);
}

TEST(cfc0_sends_no_flow_control) {
    fc_setup();
    elm_ok("ATCFC0\r");
    int before = fake_can_sent_count();

    ask_with_first_frame();

    /* Only the request went out. */
    TEST_ASSERT_EQUAL_INT(before + 1, fake_can_sent_count());
}

TEST(cfc0_shows_the_first_frame) {
    fc_setup();
    elm_ok("ATH1\r");
    elm_ok("ATCAF0\r");
    elm_ok("ATCFC0\r");

    /* Our choice, not the datasheet's (p.14 does not say what CFC0 shows): the
     * first frame is displayed, with its PCI, and nothing more is awaited. */
    TEST_ASSERT_EQUAL_STRING("7E8 10 14 49 02 01 31 44 34 \r" ELM_PROMPT,
                             ask_with_first_frame());
}

TEST(cfc0_under_caf0_shows_the_consecutive_frames_too) {
    fc_setup();
    elm_ok("ATH1\r");
    elm_ok("ATCAF0\r");
    elm_ok("ATCFC0\r");
    TEST_ASSERT_EQUAL_STRING("7E8 10 14 49 02 01 31 44 34 \r" ELM_PROMPT,
                             ask_with_first_frame());

    /* p.14: with CAF0 "no bytes will be hidden", so the consecutive frames the
     * ECU sends after the client's own flow control are shown as they came. The
     * client's 300000 is that flow control, sent as given. */
    static const uint8_t cf1[8] = {0x21, 0x49, 0x02, 0x02,
                                   0x31, 0x44, 0x34, 0x35};
    static const uint8_t cf2[8] = {0x22, 0x36, 0x37, 0x38,
                                   0x39, 0x00, 0x00, 0x00};
    fake_can_stage_response(0x7E8, 8, cf1, 5);
    fake_can_stage_response(0x7E8, 8, cf2, 5);

    TEST_ASSERT_EQUAL_STRING("7E8 21 49 02 02 31 44 34 35 \r"
                             "7E8 22 36 37 38 39 00 00 00 \r" ELM_PROMPT,
                             elm_ask("300000\r"));
}

TEST(cfc0_under_caf0_keeps_the_window_open_across_a_long_transfer) {
    fc_setup();
    elm_ok("ATH1\r");
    elm_ok("ATCAF0\r");
    elm_ok("ATCFC0\r");
    ask_with_first_frame();

    /* Forty consecutive frames, 20 ms apart. Each one restarts the collection
     * window, as the frames do in the CFC1 path. A window that is not restarted
     * runs out about ten frames in. */
    for (uint8_t sn = 1; sn <= 40; sn++) {
        uint8_t cf[8] = {(uint8_t)(0x20 | (sn & 0x0F))};
        memset(&cf[1], sn, sizeof(cf) - 1);
        fake_can_stage_response(0x7E8, 8, cf, 20);
    }

    const char *reply = elm_ask("300000\r");

    /* Each shown frame ends in a CR, and so does the prompt's "\r>". */
    int lines = 0;
    for (const char *p = reply; *p; p++) {
        if (*p == '\r')
            lines++;
    }
    TEST_ASSERT_EQUAL_INT(41, lines);
    TEST_ASSERT_EQUAL_STRING("7E8 28 28 28 28 28 28 28 28 \r" ELM_PROMPT,
                             strstr(reply, "7E8 28 28 28 28 28 28 28 28 "));
}

TEST(cfc0_under_caf0_waits_out_stmin_after_a_fast_ecu_was_learned) {
    static const uint8_t single[8] = {0x03, 0x41, 0x00, 0xBE};
    fc_setup();
    elm_ok("ATH1\r");

    /* Adaptive timing learns a window of some 30 ms from these. */
    for (int i = 0; i < 20; i++) {
        fake_can_stage_response(0x7E8, 8, single, 5);
        elm_ask("0100\r");
    }

    elm_ok("ATCAF0\r");
    elm_ok("ATCFC0\r");
    for (uint8_t sn = 1; sn <= 20; sn++) {
        uint8_t cf[8] = {(uint8_t)(0x20 | (sn & 0x0F)), sn};
        fake_can_stage_response(0x7E8, 8, cf, sn == 1 ? 5 : 127);
    }

    /* STmin 7F is the longest a client can ask for: 127 ms. */
    TEST_ASSERT_NOT_NULL(
        strstr(elm_ask("30007F\r"), "7E8 24 14 00 00 00 00 00 00 \r\r>"));
}

TEST(cfc0_under_caf0_and_cea_finds_the_consecutive_frame_after_the_address) {
    fc_setup();
    elm_ok("ATH1\r");
    elm_ok("ATCAF0\r");
    elm_ok("ATCFC0\r");
    elm_ok("ATCEA12\r");

    /* The PCI is the second byte here. F1 is not a consecutive frame, so a
     * check of the first byte would let the window run out. */
    for (uint8_t sn = 1; sn <= 40; sn++) {
        uint8_t cf[8] = {0xF1, (uint8_t)(0x20 | (sn & 0x0F)), sn};
        fake_can_stage_response(0x7E8, 8, cf, 20);
    }

    TEST_ASSERT_NOT_NULL(
        strstr(elm_ask("300000\r"), "7E8 F1 28 28 00 00 00 00 00 \r\r>"));
}

TEST(caf0_ends_a_request_while_a_periodic_id_keeps_arriving) {
    fc_setup();
    elm_ok("ATH1\r");
    elm_ok("ATCAF0\r");
    elm_ok("ATCRA3E8\r");

    /* Two seconds of a broadcast that is not ISO-TP. Its frames are shown, but
     * they must not restart the window, or the request lasts as long as the
     * traffic does. */
    static const uint8_t broadcast[8] = {0x50, 0x01, 0x02, 0x03,
                                         0x04, 0x05, 0x06, 0x07};
    for (int i = 0; i < 100; i++)
        fake_can_stage_response(0x3E8, 8, broadcast, 20);

    uint64_t start = fake_clock_ms();
    const char *reply = elm_ask("0201000000000000\r");

    TEST_ASSERT_NOT_NULL(strstr(reply, "3E8 50 01 02 03 04 05 06 07 \r"));
    TEST_ASSERT_TRUE(fake_clock_ms() - start < 500);
}

TEST(cfc1_turns_the_reply_back_on) {
    fc_setup();
    elm_ok("ATCFC0\r");
    elm_ok("ATCFC1\r");

    ask_with_first_frame();

    TEST_ASSERT_EQUAL_INT(0x30, last_sent()->data[0]);
}

TEST(at_d_restores_cfc1_and_clears_the_user_reply) {
    fc_setup();
    elm_ok("ATCFC0\r");
    elm_ok("ATFCSH7E8\r");
    elm_ok("ATFCSD001122\r");
    elm_ok("ATFCSM1\r");

    /* AT D restores the defaults (p.18), so the first frame gets the adapter's
     * own reply again, on 7E0, not the user's on 7E8. */
    elm_ask("ATD\r");
    fc_setup();

    ask_with_first_frame();

    TEST_ASSERT_EQUAL_INT(0x7E0, last_sent()->id);
    TEST_ASSERT_EQUAL_INT(0x30, last_sent()->data[0]);
}

TEST(fc_sm1_sends_the_user_bytes_on_the_header_id) {
    fc_setup();
    elm_ok("ATFC SH 7E8\r");
    elm_ok("ATFC SD 00 11 22\r");
    elm_ok("ATFC SM 1\r");

    ask_with_first_frame();

    /* p.63: the user supplies the ID and the data, and the padding fills the
     * rest of the frame. The example there is "7E8 00 11 22". */
    const struct can_frame *f = last_sent();
    TEST_ASSERT_EQUAL_INT(0x7E8, f->id);
    TEST_ASSERT_EQUAL_MEM("\x00\x11\x22\x00\x00\x00\x00\x00", f->data, 8);
}

TEST(fc_sm2_sends_the_user_bytes_on_the_first_frame_id) {
    fc_setup();
    elm_ok("ATFC SD 30 00 0A\r");
    elm_ok("ATFC SM 2\r");

    ask_with_first_frame();

    /* p.63: mode 2 keeps the ID the first frame gave, and uses the user data.
     */
    const struct can_frame *f = last_sent();
    TEST_ASSERT_EQUAL_INT(0x7E0, f->id);
    TEST_ASSERT_EQUAL_INT(0x30, f->data[0]);
    TEST_ASSERT_EQUAL_INT(0x00, f->data[1]);
    TEST_ASSERT_EQUAL_INT(0x0A, f->data[2]);
}

TEST(fc_sm1_takes_a_29_bit_header) {
    fc_setup();
    elm_ok("ATFC SH 18DA00F1\r");
    elm_ok("ATFC SD 30 00 00\r");
    elm_ok("ATFC SM 1\r");

    ask_with_first_frame();

    /* Eight digits are a 29 bit ID, so the extended flag is set. */
    TEST_ASSERT_EQUAL_INT((int)(0x18DA00F1u | CAN_EFF_FLAG),
                          (int)last_sent()->id);
}

TEST(fc_sh_cuts_the_top_bit_of_three_digits) {
    fc_setup();
    elm_ok("ATFC SH 8E8\r");
    elm_ok("ATFC SD 30 00 00\r");
    elm_ok("ATFC SM 1\r");

    ask_with_first_frame();

    /* p.63: only the rightmost 11 bits are used, so 8E8 is 0E8. */
    TEST_ASSERT_EQUAL_INT(0x0E8, last_sent()->id);
}

TEST(fc_sm1_under_cea_sends_the_bytes_as_given) {
    fc_setup();
    /* The p.64 example: AT CEA 04 with AT FC SD 04 30 FF 00 in mode 1 on 7B0.
     * The address is one of the user's bytes, so nothing is added to it. */
    elm_ok("ATCEA04\r");
    elm_ok("ATFC SH 7B0\r");
    elm_ok("ATFC SD 04 30 FF 00\r");
    elm_ok("ATFC SM 1\r");
    static const uint8_t addressed_first[8] = {0xF1, 0x10, 0x14, 0x49,
                                               0x02, 0x01, 0x31, 0x44};
    fake_can_stage_response(0x7E8, 8, addressed_first, 5);

    elm_ask("0100\r");

    /* p.64: 7B0 04 30 FF 00 00 00 00 00 on the wire. */
    const struct can_frame *f = last_sent();
    TEST_ASSERT_EQUAL_HEX32(0x7B0, f->id);
    TEST_ASSERT_EQUAL_MEM("\x04\x30\xFF\x00\x00\x00\x00\x00", f->data, 8);
}

TEST(fc_sm1_needs_a_header_and_data) {
    fc_setup();

    /* p.62: "You must set the headers and data first". */
    TEST_ASSERT_EQUAL_STRING("?\r" ELM_PROMPT, elm_ask("ATFC SM 1\r"));

    elm_ok("ATFC SD 00 11 22\r");
    TEST_ASSERT_EQUAL_STRING("?\r" ELM_PROMPT, elm_ask("ATFC SM 1\r"));

    elm_ok("ATFC SD 00 11 22\r");
    elm_ok("ATFC SH 7E8\r");
    elm_ok("ATFC SM 1\r");
}

TEST(fc_sm2_needs_data) {
    fc_setup();

    /* p.63: mode 2 takes the ID from the frame, but still needs the data. */
    TEST_ASSERT_EQUAL_STRING("?\r" ELM_PROMPT, elm_ask("ATFC SM 2\r"));
}

TEST(fc_modes_8_9_and_a_are_refused_for_now) {
    fc_setup();
    elm_ok("ATFC SH 7E8\r");
    elm_ok("ATFC SD 00\r");

    /* Firmware 2.3 modes answer every message, not just first frames (p.63). */
    TEST_ASSERT_EQUAL_STRING("?\r" ELM_PROMPT, elm_ask("ATFC SM 8\r"));
    TEST_ASSERT_EQUAL_STRING("?\r" ELM_PROMPT, elm_ask("ATFC SM 9\r"));
    TEST_ASSERT_EQUAL_STRING("?\r" ELM_PROMPT, elm_ask("ATFC SM A\r"));
    TEST_ASSERT_EQUAL_STRING("?\r" ELM_PROMPT, elm_ask("ATFC SM 3\r"));
}

TEST(fc_header_and_data_lengths_are_checked) {
    fc_setup();

    TEST_ASSERT_EQUAL_STRING("?\r" ELM_PROMPT, elm_ask("ATFC SH 7E\r"));
    TEST_ASSERT_EQUAL_STRING("?\r" ELM_PROMPT, elm_ask("ATFC SH 7EX\r"));
    TEST_ASSERT_EQUAL_STRING("?\r" ELM_PROMPT, elm_ask("ATFC SD\r"));
    TEST_ASSERT_EQUAL_STRING("?\r" ELM_PROMPT, elm_ask("ATFC SD 0\r"));
    /* Six bytes is more than the five p.62 allows. */
    TEST_ASSERT_EQUAL_STRING("?\r" ELM_PROMPT,
                             elm_ask("ATFC SD 00 11 22 33 44 55\r"));
}

TEST(cfc_takes_only_0_or_1) {
    fc_setup();

    TEST_ASSERT_EQUAL_STRING("?\r" ELM_PROMPT, elm_ask("ATCFC2\r"));
    TEST_ASSERT_EQUAL_STRING("?\r" ELM_PROMPT, elm_ask("ATCFC01\r"));
}
