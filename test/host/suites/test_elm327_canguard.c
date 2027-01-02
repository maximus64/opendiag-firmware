/* SPDX-License-Identifier: GPL-3.0-only */
/**
 * @file test_elm327_canguard.c
 * @brief The ELM327 search checks the bus on pins 6 and 14 before it sends.
 *
 * ELM327DSL v2.3 p.65 and p.76. During a search the datasheet measures the
 * signal, and sends on CAN only when the protocol's rate matches it, or when
 * PP 28 says otherwise. A protocol the client named with AT SP is not checked.
 * PP 28 is written in two steps and takes effect when the defaults are
 * restored (p.71).
 */

#include "elm327_harness.h"

#define SEARCHING "SEARCHING...\r"

/* Protocol 6, 11 bit 500 kbaud, and 8, 11 bit 250 kbaud, replies on 7E8. */
static const uint8_t can_reply[8] = {0x06, 0x41, 0x00, 0xBE,
                                     0x3F, 0xB8, 0x13, 0x00};
#define CAN_11BIT_REPLY_ID 0x7E8

/** Whether the driver was opened to transmit at @p bitrate, not just listen. */
static bool transmit_opened_at(uint32_t bitrate) {
    for (int i = 0; i < fake_can_open_count(); i++) {
        if (!fake_can_open_listen(i) && fake_can_open_bitrate(i) == bitrate) {
            return true;
        }
    }
    return false;
}

/** How many times the driver was opened to listen only. */
static int listen_opens(void) {
    int n = 0;

    for (int i = 0; i < fake_can_open_count(); i++) {
        if (fake_can_open_listen(i)) {
            n++;
        }
    }
    return n;
}

/** Turn the command grammar's echo off and the header display on. */
static void search_setup(void) {
    elm_echo_off();
    elm_ok("ATH1\r");
}

TEST(a_quiet_bus_is_listened_to_once_before_the_first_send) {
    search_setup();
    fake_can_stage_response(CAN_11BIT_REPLY_ID, 8, can_reply, 5);

    TEST_ASSERT_EQUAL_STRING(SEARCHING
                             "7E8 06 41 00 BE 3F B8 13 00 \r" ELM_PROMPT,
                             elm_ask("0100\r"));

    /* One listen-only window reads the bus, and only then does the protocol
     * open to transmit. */
    TEST_ASSERT_EQUAL_INT(2, fake_can_open_count());
    TEST_ASSERT_TRUE(fake_can_open_listen(0));
    TEST_ASSERT_EQUAL_INT(500000, fake_can_open_bitrate(0));
    TEST_ASSERT_FALSE(fake_can_open_listen(1));
    TEST_ASSERT_EQUAL_INT(500000, fake_can_open_bitrate(1));
}

TEST(one_search_classifies_the_bus_once_however_many_protocols_it_tries) {
    search_setup();

    TEST_ASSERT_EQUAL_STRING(SEARCHING "UNABLE TO CONNECT\r" ELM_PROMPT,
                             elm_ask("0100\r"));

    /* Four CAN protocols were attempted, and the bus was read once. */
    TEST_ASSERT_EQUAL_INT(1, listen_opens());
}

/** How long a search takes, on a bus carrying @p frames frames at 500k. */
static uint32_t search_ms(int frames) {
    fake_can_set_signal(500000, frames, 4);
    fake_can_stage_response(CAN_11BIT_REPLY_ID, 8, can_reply, 5);

    uint64_t start = fake_clock_ms();
    TEST_ASSERT_EQUAL_STRING(SEARCHING
                             "7E8 06 41 00 BE 3F B8 13 00 \r" ELM_PROMPT,
                             elm_ask("0100\r"));
    return (uint32_t)(fake_clock_ms() - start);
}

TEST(listening_stops_at_the_first_frame) {
    search_setup();
    uint32_t quiet = search_ms(0);

    elm_ask("ATZ\r");
    search_setup();
    uint32_t busy = search_ms(3);

    /* One frame settles the rate. Only a silent bus costs the whole window. */
    TEST_ASSERT_EQUAL_INT(ELM327_CAN_SIGNAL_WINDOW_MS, quiet - busy);
}

TEST(a_noisy_500k_reading_with_a_silent_250k_window_is_quiet) {
    search_setup();
    /* The 500 kbit/s window sees errors and no frames. The 250 kbit/s window is
     * silent with no errors, so nothing is on the wire: QUIET, and the search
     * sends on the standard-rate CAN protocols. That is the trade-off the owner
     * asked for (see elm327_can_classify). */
    fake_can_script_open(0, 0, 0, 4);
    fake_can_stage_response(CAN_11BIT_REPLY_ID, 8, can_reply, 5);

    TEST_ASSERT_EQUAL_STRING(SEARCHING
                             "7E8 06 41 00 BE 3F B8 13 00 \r" ELM_PROMPT,
                             elm_ask("0100\r"));

    TEST_ASSERT_TRUE(transmit_opened_at(500000));
}

TEST(a_noisy_250k_window_refuses_can_for_that_search) {
    search_setup();
    /* Errors in both windows and no frames: the bus is at some other rate, so
     * the search must not send on a standard rate into it. */
    fake_can_script_open(0, 0, 0, 4);
    fake_can_script_open(1, 0, 0, 4);
    fake_can_stage_response(CAN_11BIT_REPLY_ID, 8, can_reply, 5);

    TEST_ASSERT_EQUAL_STRING(SEARCHING "UNABLE TO CONNECT\r" ELM_PROMPT,
                             elm_ask("0100\r"));

    TEST_ASSERT_FALSE(transmit_opened_at(500000));
    TEST_ASSERT_FALSE(transmit_opened_at(250000));
}

TEST(a_bus_error_left_by_an_earlier_session_does_not_refuse_a_quiet_bus) {
    search_setup();
    /* An earlier session left three errors on the driver's count. The search
     * opens the bus, which clears that count, and the bus is quiet. The
     * baseline must be read after the open, or the difference wraps, the bus
     * looks noisy at both rates, and every CAN protocol is refused. */
    fake_can_stage_bus_errors(3);
    fake_can_stage_response(CAN_11BIT_REPLY_ID, 8, can_reply, 5);

    TEST_ASSERT_EQUAL_STRING(SEARCHING
                             "7E8 06 41 00 BE 3F B8 13 00 \r" ELM_PROMPT,
                             elm_ask("0100\r"));

    TEST_ASSERT_TRUE(transmit_opened_at(500000));
}

TEST(the_next_request_reads_the_bus_again_after_a_refused_search) {
    search_setup();
    fake_can_script_open(0, 0, 0, 4);
    fake_can_script_open(1, 0, 0, 4);
    elm_ask("0100\r");

    /* The noise has gone. The next search reads a quiet bus and sends. */
    fake_can_stage_response(CAN_11BIT_REPLY_ID, 8, can_reply, 5);
    TEST_ASSERT_EQUAL_STRING(SEARCHING
                             "7E8 06 41 00 BE 3F B8 13 00 \r" ELM_PROMPT,
                             elm_ask("0100\r"));
    TEST_ASSERT_TRUE(transmit_opened_at(500000));
}

TEST(a_250k_bus_is_not_sent_to_at_500k_and_the_search_reaches_250k) {
    search_setup();
    fake_can_set_signal(250000, 2, 4);
    fake_can_stage_response(CAN_11BIT_REPLY_ID, 8, can_reply, 5);

    TEST_ASSERT_EQUAL_STRING(SEARCHING
                             "7E8 06 41 00 BE 3F B8 13 00 \r" ELM_PROMPT,
                             elm_ask("0100\r"));

    TEST_ASSERT_FALSE(transmit_opened_at(500000));
    TEST_ASSERT_TRUE(transmit_opened_at(250000));
    TEST_ASSERT_EQUAL_STRING("A8\r" ELM_PROMPT, elm_ask("ATDPN\r"));
}

TEST(a_bus_at_another_rate_is_not_transmitted_on_at_all) {
    search_setup();
    /* 125 kbit/s: errors at 500 and nothing at 250, so the signal is neither
     * standard rate. The search must not send on a standard rate into it. */
    fake_can_set_signal(125000, 2, 4);

    TEST_ASSERT_EQUAL_STRING(SEARCHING "UNABLE TO CONNECT\r" ELM_PROMPT,
                             elm_ask("0100\r"));

    TEST_ASSERT_FALSE(transmit_opened_at(500000));
    TEST_ASSERT_FALSE(transmit_opened_at(250000));
}

TEST(a_search_that_skips_can_still_starts_k_line_afresh) {
    static const uint8_t reply[] = {0x48, 0x6B, 0x10, 0x41, 0x00, 0xBE, 0x22};

    elm_echo_off();
    elm_kline_select("ATSP4\r");
    elm_ok("ATSP0\r");

    /* The ECU dropped the session, so the first attempt gets no answer, and
     * the CAN pins carry a rate the search must not send on. The K-Line
     * attempts after that need an initialisation: what is left of the old
     * session answers nothing (ELM327DSL p.35). */
    fake_can_set_signal(125000, 2, 4);
    elm_ask("0100\r");

    TEST_ASSERT_FALSE(transmit_opened_at(500000));
    TEST_ASSERT_FALSE(transmit_opened_at(250000));
    TEST_ASSERT_TRUE(fake_bus_sync_count() > 0);
    TEST_ASSERT_EQUAL_INT(2, fake_bus_setup_count(FAKE_BUS_KLINE));

    /* The adapter still finds the ECU on the next request. */
    fake_bus_stage_response(FAKE_BUS_KLINE, reply, sizeof(reply), 5);
    TEST_ASSERT_EQUAL_STRING(SEARCHING "41 00 BE \r" ELM_PROMPT,
                             elm_ask("0100\r"));
}

TEST(a_bus_that_cannot_be_listened_to_is_not_transmitted_on) {
    search_setup();
    fake_can_fail_setup(true);

    TEST_ASSERT_EQUAL_STRING(SEARCHING "UNABLE TO CONNECT\r" ELM_PROMPT,
                             elm_ask("0100\r"));

    TEST_ASSERT_FALSE(transmit_opened_at(500000));
    TEST_ASSERT_FALSE(transmit_opened_at(250000));
}

TEST(a_named_protocol_is_sent_without_listening_first) {
    search_setup();
    fake_can_set_signal(250000, 2, 4);

    /* AT SP 6 is a choice, not a search, so the datasheet's measurement does
     * not apply. The bus opens to transmit and the request goes out on it. */
    elm_ok("ATSP6\r");
    TEST_ASSERT_EQUAL_STRING("NO DATA\r" ELM_PROMPT, elm_ask("0100\r"));

    TEST_ASSERT_EQUAL_INT(0, listen_opens());
    TEST_ASSERT_TRUE(transmit_opened_at(500000));
}

TEST(a_bus_that_is_quiet_is_refused_when_pp28_bit0_is_cleared_and_active) {
    search_setup();

    /* 0x7E clears bit 0: a quiet bus is not to be sent on. */
    elm_ok("ATPP28SV7E\r");
    elm_ok("ATPP28ON\r");
    /* Stored but not in force: a parameter takes effect at the defaults. */
    TEST_ASSERT_EQUAL_HEX32(ELM327_PP28_DEFAULT, elm327_pp28_active());

    /* AT D restores the defaults, and now the stored value is in force. */
    elm_ask("ATD\r");
    elm_echo_off();
    elm_ok("ATH1\r");
    TEST_ASSERT_EQUAL_HEX32(0x7E, elm327_pp28_active());

    fake_can_stage_response(CAN_11BIT_REPLY_ID, 8, can_reply, 5);
    TEST_ASSERT_EQUAL_STRING(SEARCHING "UNABLE TO CONNECT\r" ELM_PROMPT,
                             elm_ask("0100\r"));
    TEST_ASSERT_FALSE(transmit_opened_at(500000));
}

TEST(pp28_off_returns_the_datasheet_default_at_the_next_defaults_restore) {
    search_setup();

    elm_ok("ATPP28SV3F\r");
    elm_ok("ATPP28ON\r");
    elm_ask("ATD\r");
    TEST_ASSERT_EQUAL_HEX32(0x3F, elm327_pp28_active());

    elm_echo_off();
    elm_ok("ATPP28OFF\r");
    elm_ask("ATD\r");
    TEST_ASSERT_EQUAL_HEX32(ELM327_PP28_DEFAULT, elm327_pp28_active());
}

TEST(ffoff_clears_every_stored_parameter) {
    search_setup();

    elm_ok("ATPP28SV3F\r");
    elm_ok("ATPP28ON\r");
    elm_ask("ATD\r");
    elm_echo_off();

    elm_ok("ATPPFFOFF\r");
    elm_ask("ATD\r");
    TEST_ASSERT_EQUAL_HEX32(ELM327_PP28_DEFAULT, elm327_pp28_active());

    /* And not only in RAM: the next power-on reads the same thing back. */
    elm327_pp_load();
    TEST_ASSERT_EQUAL_HEX32(ELM327_PP28_DEFAULT, elm327_pp28_active());
}

TEST(a_stored_value_survives_a_power_cycle) {
    search_setup();

    elm_ok("ATPP28SV3F\r");
    elm_ok("ATPP28ON\r");
    TEST_ASSERT_TRUE(fake_nvs_has("elm327", "pp28"));

    /* Power on: the front-end reads NVS and applies the defaults. */
    elm327_pp_load();
    TEST_ASSERT_EQUAL_HEX32(0x3F, elm327_pp28_active());
}

TEST(a_write_that_is_not_stored_is_refused_and_changes_nothing) {
    search_setup();

    elm_ok("ATPP28SV3F\r");
    fake_nvs_fail_writes(true);
    TEST_ASSERT_EQUAL_STRING("?\r" ELM_PROMPT, elm_ask("ATPP28ON\r"));
    fake_nvs_fail_writes(false);

    elm_ask("ATD\r");
    elm_echo_off();
    TEST_ASSERT_EQUAL_HEX32(ELM327_PP28_DEFAULT, elm327_pp28_active());
    TEST_ASSERT_FALSE(fake_nvs_has("elm327", "pp28on"));
}

TEST(an_at_pp_argument_the_datasheet_does_not_define_is_refused) {
    search_setup();

    /* Only PP 28 is kept here, and only the forms of p.71. */
    TEST_ASSERT_EQUAL_STRING("?\r" ELM_PROMPT, elm_ask("ATPP01ON\r"));
    TEST_ASSERT_EQUAL_STRING("?\r" ELM_PROMPT, elm_ask("ATPP28SVZZ\r"));
    TEST_ASSERT_EQUAL_STRING("?\r" ELM_PROMPT, elm_ask("ATPP28SV7\r"));
    TEST_ASSERT_EQUAL_STRING("?\r" ELM_PROMPT, elm_ask("ATPP28XX\r"));
    TEST_ASSERT_EQUAL_HEX32(ELM327_PP28_DEFAULT, elm327_pp28_active());
}
