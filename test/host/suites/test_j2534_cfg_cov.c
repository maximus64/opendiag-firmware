/* SPDX-License-Identifier: GPL-3.0-only */
#include <string.h>
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "fake_board.h"
#include "fake_bus.h"
#include "fake_bus_tx_worker.h"
#include "fake_can_bus.h"
#include "fake_clock.h"
#include "fake_port.h"
#include "j2534.h"
#include "j2534.pb.h"
#include "pb_decode.h"
#include "pb_encode.h"
#include "rx_config.h"
#include "td_test.h"

static opendiag_Request req;
static opendiag_Response res;
static uint8_t encoded[J2534_RPC_MAX], reply[J2534_RPC_MAX];
static uint32_t dev;
static uint32_t wire_call(void);

static void command(unsigned tag) {
    memset(&req, 0, sizeof(req));
    req.which_command = tag;
}
static uint32_t call(void) {
    pb_ostream_t output = pb_ostream_from_buffer(encoded, sizeof(encoded));
    TEST_ASSERT_TRUE(pb_encode(&output, opendiag_Request_fields, &req));
    size_t len = j2534_core_request(req.which_command - 1, encoded,
                                    output.bytes_written, reply);
    pb_istream_t input = pb_istream_from_buffer(reply, len);
    memset(&res, 0, sizeof(res));
    TEST_ASSERT_TRUE(pb_decode(&input, opendiag_Response_fields, &res));
    return res.status;
}
static uint32_t connect_can(uint32_t flags) {
    command(opendiag_Request_connect_tag);
    req.command.connect = (opendiag_Connect){.device = dev,
                                             .protocol = J2534_CAN,
                                             .flags = flags,
                                             .baudrate = 500000,
                                             .connector = 1,
                                             .pins_count = 2,
                                             .pins = {6, 14}};
    TEST_ASSERT_EQUAL_INT(0, call());
    return res.id;
}
static uint32_t logical(uint32_t physical, bool extended) {
    command(opendiag_Request_logical_connect_tag);
    opendiag_LogicalConnect *c = &req.command.logical_connect;
    c->physical = physical;
    c->protocol = J2534_ISOTP;
    c->local_flags = extended ? J2534_ADDR : 0;
    c->remote_flags = c->local_flags | J2534_PAD;
    c->local_address.size = c->remote_address.size = extended ? 5 : 4;
    memcpy(c->local_address.bytes, "\0\0\x07\xe8\xf1", 5);
    memcpy(c->remote_address.bytes, "\0\0\x07\xe0\x10", 5);
    TEST_ASSERT_EQUAL_INT(0, call());
    return res.id;
}
static uint32_t filter(uint32_t ch, uint32_t type, uint8_t mask,
                       uint8_t pattern) {
    command(opendiag_Request_start_filter_tag);
    req.command.start_filter = (opendiag_Filter){.channel = ch, .type = type};
    req.command.start_filter.mask.size = req.command.start_filter.pattern.size =
        1;
    req.command.start_filter.mask.bytes[0] = mask;
    req.command.start_filter.pattern.bytes[0] = pattern;
    TEST_ASSERT_EQUAL_INT(0, call());
    return res.id;
}
static void queue(uint32_t ch, uint32_t proto, uint32_t flags,
                  const uint8_t *data, size_t len) {
    command(opendiag_Request_queue_tag);
    req.command.queue.channel = ch;
    req.command.queue.has_message = true;
    opendiag_Message *m = &req.command.queue.message;
    m->protocol = proto;
    m->handle = 42;
    m->tx_flags = flags;
    m->data.size = len;
    memcpy(m->data.bytes, data, len);
}
static uint32_t read_message(uint32_t ch) {
    command(opendiag_Request_read_tag);
    req.command.read.id = ch;
    return call();
}
void td_setup(void) {
    static bool initialized;
    if (!initialized) {
        TEST_ASSERT_EQUAL_INT(ESP_OK, comm_iface_init());
        fake_port_register_all();
        initialized = true;
    }
    j2534_core_stop();
    TEST_ASSERT_EQUAL_INT(ESP_OK, vif_init());
    fake_bus_tx_hold(false);
    fake_bus_tx_hold_completion(false);
    fake_clock_reset();
    fake_can_reset();
    fake_bus_reset_all();
    fake_port_reset();
    idf_stub_set_created_task(xTaskGetCurrentTaskHandle());
    TEST_ASSERT_EQUAL_INT(ESP_OK, vif_link_start(&j2534_frontend));
    vif_shell_bind();
    vif_link_set_port(fake_port_id(0));
    TEST_ASSERT_TRUE(j2534_frontend.start());
    command(opendiag_Request_open_tag);
    TEST_ASSERT_EQUAL_INT(0, call());
    dev = res.id;
}
void td_teardown(void) {
    j2534_frontend.stop();
    vif_bus_release_all(VIF_OWNER_LINK);
    vif_bus_release_all(VIF_OWNER_SHELL);
    vif_pin_release_all(VIF_OWNER_LINK);
    vif_pin_release_all(VIF_OWNER_SHELL);
    TEST_ASSERT_EQUAL_INT(0, idf_stub_lock_balance());
}
TEST(capabilities_are_explicit_about_limits) {
    command(opendiag_Request_capabilities_tag);
    TEST_ASSERT_EQUAL_INT(0, call());
    TEST_ASSERT_TRUE(res.has_capabilities);
    TEST_ASSERT_FALSE(res.capabilities.full_j2534_compliance);
    TEST_ASSERT_EQUAL_INT(2, res.capabilities.logical_channels);
    TEST_ASSERT_EQUAL_INT(6, res.capabilities.protocols_count);
}
TEST(device_and_channel_handles_are_validated) {
    command(opendiag_Request_open_tag);
    TEST_ASSERT_EQUAL_INT(J2534_IN_USE, call());
    command(opendiag_Request_close_tag);
    req.command.close.id = dev + 1;
    TEST_ASSERT_EQUAL_INT(J2534_DEVICE, call());
    TEST_ASSERT_EQUAL_INT(J2534_CHANNEL, read_message(0));
    command(opendiag_Request_close_tag);
    req.command.close.id = dev;
    TEST_ASSERT_EQUAL_INT(0, call());
    TEST_ASSERT_EQUAL_INT(J2534_NOT_OPEN, read_message(123));
}
TEST(conflicting_open_does_not_reconfigure_existing_driver) {
    uint32_t ch = connect_can(0);
    command(opendiag_Request_connect_tag);
    req.command.connect = (opendiag_Connect){.device = dev,
                                             .protocol = J2534_CAN,
                                             .baudrate = 250000,
                                             .connector = 1,
                                             .pins_count = 2,
                                             .pins = {6, 14}};
    TEST_ASSERT_EQUAL_INT(J2534_CONFLICT, call());
    TEST_ASSERT_EQUAL_INT(500000, fake_can_last_baud());
    TEST_ASSERT_EQUAL_INT(J2534_EMPTY, read_message(ch));
}
TEST(shell_claim_is_respected) {
    vif_bus_cfg_t cfg = {.bitrate = 500000};
    TEST_ASSERT_EQUAL_INT(ESP_OK,
                          vif_bus_open(VIF_OWNER_SHELL, VIF_BUS_CAN, &cfg));
    command(opendiag_Request_connect_tag);
    req.command.connect = (opendiag_Connect){.device = dev,
                                             .protocol = J2534_CAN,
                                             .baudrate = 500000,
                                             .connector = 1,
                                             .pins_count = 2,
                                             .pins = {6, 14}};
    TEST_ASSERT_EQUAL_INT(J2534_CONFLICT, call());
    TEST_ASSERT_TRUE(vif_bus_is_open(VIF_OWNER_SHELL, VIF_BUS_CAN));
}
TEST(default_filter_blocks_and_block_overrides_pass) {
    uint32_t ch = connect_can(0);
    const uint8_t data[] = {1, 2, 3};
    fake_can_stage_stale(0x7e8, 3, data);
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(J2534_EMPTY, read_message(ch));
    filter(ch, 1, 0, 0);
    fake_can_stage_stale(0x7e8, 3, data);
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(0, read_message(ch));
    TEST_ASSERT_EQUAL_INT(7, res.message.data.size);
    TEST_ASSERT_EQUAL_MEM("\0\0\x07\xe8\x01\x02\x03", res.message.data.bytes,
                          7);
    TEST_ASSERT_EQUAL_INT(7, res.message.extra_data_index);
    filter(ch, 2, 0, 0);
    fake_can_stage_stale(0x7e8, 3, data);
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(J2534_EMPTY, read_message(ch));
}
TEST(queued_is_not_transmitted_until_poll_and_completion_bypasses_filter) {
    uint32_t ch = connect_can(0);
    queue(ch, J2534_CAN, 0, (const uint8_t *)"\0\0\x07\xdf\x01\x02", 6);
    TEST_ASSERT_EQUAL_INT(0, call());
    TEST_ASSERT_EQUAL_INT(0, fake_can_sent_count());
    TEST_ASSERT_EQUAL_INT(J2534_FULL, call());
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(1, fake_can_sent_count());
    TEST_ASSERT_EQUAL_INT(0, read_message(ch));
    TEST_ASSERT_EQUAL_INT(J2534_TX_SUCCESS, res.message.rx_status);
    TEST_ASSERT_EQUAL_INT(42, res.message.handle);
    TEST_ASSERT_EQUAL_INT(0, res.message.data.size);
}
TEST(failed_send_produces_failed_indication) {
    uint32_t ch = connect_can(0);
    queue(ch, J2534_CAN, 0, (const uint8_t *)"\0\0\x07\xdf", 4);
    TEST_ASSERT_EQUAL_INT(0, call());
    fake_can_fail_next_send();
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(0, read_message(ch));
    TEST_ASSERT_EQUAL_INT(J2534_TX_FAILED, res.message.rx_status);
}
TEST(invalid_can_identifiers_and_protocols_are_rejected) {
    uint32_t ch = connect_can(0);
    queue(ch, J2534_CAN, 0, (const uint8_t *)"\0\0\x08\x00", 4);
    TEST_ASSERT_EQUAL_INT(J2534_MSG, call());
    req.command.queue.message.protocol = J2534_ISOTP;
    TEST_ASSERT_EQUAL_INT(J2534_MSG_PROTOCOL, call());
    TEST_ASSERT_EQUAL_INT(0, fake_can_sent_count());
}
TEST(logical_single_frame_receive_is_independent_of_physical_filter) {
    uint32_t p = connect_can(0), ch = logical(p, false);
    const uint8_t data[] = {3, 0x41, 0x0c, 0x55, 0, 0, 0, 0};
    fake_can_stage_stale(0x7e8, 8, data);
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(0, read_message(ch));
    TEST_ASSERT_EQUAL_INT(J2534_ISOTP, res.message.protocol);
    TEST_ASSERT_EQUAL_MEM("\0\0\x07\xe8\x41\x0c\x55", res.message.data.bytes,
                          7);
    TEST_ASSERT_EQUAL_INT(J2534_EMPTY, read_message(p));
}
TEST(logical_multiframe_receive_emits_start_and_flow_control) {
    uint32_t ch = logical(connect_can(0), false);
    const uint8_t first[] = {0x10, 10, 1, 2, 3, 4, 5, 6};
    const uint8_t last[] = {0x21, 7, 8, 9, 10, 0, 0, 0};
    fake_can_stage_stale(0x7e8, 8, first);
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(1, fake_can_sent_count());
    TEST_ASSERT_EQUAL_INT(0x7e0, fake_can_sent(0)->id);
    TEST_ASSERT_EQUAL_INT(0x30, fake_can_sent(0)->data[0]);
    TEST_ASSERT_EQUAL_INT(0, read_message(ch));
    TEST_ASSERT_EQUAL_INT(J2534_START, res.message.rx_status);
    TEST_ASSERT_EQUAL_INT(0, res.message.extra_data_index);
    fake_can_stage_stale(0x7e8, 8, last);
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(0, read_message(ch));
    TEST_ASSERT_EQUAL_INT(14, res.message.data.size);
    for (unsigned i = 0; i < 10; i++)
        TEST_ASSERT_EQUAL_INT(i + 1, res.message.data.bytes[i + 4]);
}
TEST(logical_transmit_waits_for_flow_control) {
    uint32_t ch = logical(connect_can(0), false);
    const uint8_t msg[] = {0, 0, 7, 0xe0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10};
    queue(ch, J2534_ISOTP, J2534_PAD, msg, sizeof(msg));
    TEST_ASSERT_EQUAL_INT(0, call());
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(1, fake_can_sent_count());
    TEST_ASSERT_EQUAL_INT(0x10, fake_can_sent(0)->data[0]);
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(1, fake_can_sent_count());
    const uint8_t fc[] = {0x30, 0, 0, 0, 0, 0, 0, 0};
    fake_can_stage_stale(0x7e8, 8, fc);
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(2, fake_can_sent_count());
    TEST_ASSERT_EQUAL_INT(0x21, fake_can_sent(1)->data[0]);
    TEST_ASSERT_EQUAL_INT(0, read_message(ch));
    TEST_ASSERT_EQUAL_INT(J2534_TX_SUCCESS, res.message.rx_status);
}
TEST(parent_disconnect_invalidates_logical_handle) {
    uint32_t p = connect_can(0), ch = logical(p, false);
    command(opendiag_Request_disconnect_tag);
    req.command.disconnect.id = p;
    TEST_ASSERT_EQUAL_INT(0, call());
    TEST_ASSERT_EQUAL_INT(J2534_CHANNEL, read_message(ch));
    TEST_ASSERT_FALSE(fake_can_is_up());
}
TEST(failed_close_retains_handle_for_retry) {
    command(opendiag_Request_connect_tag);
    req.command.connect = (opendiag_Connect){.device = dev,
                                             .protocol = J2534_VPW,
                                             .baudrate = 10400,
                                             .connector = 1,
                                             .pins_count = 1,
                                             .pins = {2}};
    TEST_ASSERT_EQUAL_INT(0, call());
    uint32_t ch = res.id;
    fake_bus_close_result(FAKE_BUS_J1850_VPW, ESP_FAIL);
    command(opendiag_Request_disconnect_tag);
    req.command.disconnect.id = ch;
    TEST_ASSERT_EQUAL_INT(J2534_FAILED, call());
    fake_bus_close_result(FAKE_BUS_J1850_VPW, ESP_OK);
    TEST_ASSERT_EQUAL_INT(0, call());
}
TEST(protobuf_rejects_truncation_and_wrong_command) {
    const uint8_t truncated[] = {0x22, 10, 1};
    size_t n = j2534_core_request(3, truncated, sizeof(truncated), reply);
    pb_istream_t in = pb_istream_from_buffer(reply, n);
    TEST_ASSERT_TRUE(pb_decode(&in, opendiag_Response_fields, &res));
    TEST_ASSERT_EQUAL_INT(J2534_MSG, res.status);
    const uint8_t open[] = {0x12, 0};
    n = j2534_core_request(3, open, sizeof(open), reply);
    in = pb_istream_from_buffer(reply, n);
    TEST_ASSERT_TRUE(pb_decode(&in, opendiag_Response_fields, &res));
    TEST_ASSERT_EQUAL_INT(J2534_MSG, res.status);
}

TEST(maximum_isotp_payload_survives_protobuf_and_reassembly) {
    uint32_t ch = logical(connect_can(0), false);
    uint8_t first[] = {0x1f, 0xff, 0, 1, 2, 3, 4, 5};
    fake_can_stage_stale(0x7e8, 8, first);
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(0, read_message(ch));
    TEST_ASSERT_EQUAL_INT(J2534_START, res.message.rx_status);
    unsigned offset = 6, seq = 1;
    while (offset < 4095) {
        uint8_t cf[8] = {0};
        cf[0] = 0x20 | (seq++ & 15);
        unsigned n = 4095 - offset < 7 ? 4095 - offset : 7;
        for (unsigned i = 0; i < n; i++)
            cf[i + 1] = (uint8_t)(offset + i);
        fake_can_stage_stale(0x7e8, 8, cf);
        j2534_core_poll();
        offset += n;
    }
    command(opendiag_Request_read_tag);
    req.command.read.id = ch;
    TEST_ASSERT_EQUAL_INT(0, wire_call());
    TEST_ASSERT_EQUAL_INT(4099, res.message.data.size);
    for (unsigned i = 0; i < 4095; i++)
        TEST_ASSERT_EQUAL_INT((uint8_t)i, res.message.data.bytes[i + 4]);
}
TEST(extended_address_is_preserved) {
    uint32_t ch = logical(connect_can(0), true);
    const uint8_t sf[] = {0xf1, 2, 0x41, 0x00, 0, 0, 0, 0};
    fake_can_stage_stale(0x7e8, 8, sf);
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(0, read_message(ch));
    TEST_ASSERT_EQUAL_INT(J2534_ADDR, res.message.rx_status);
    TEST_ASSERT_EQUAL_MEM("\0\0\x07\xe8\xf1\x41\0", res.message.data.bytes, 7);
}
TEST(flow_control_timeout_reports_failure) {
    uint32_t ch = logical(connect_can(0), false);
    uint8_t data[14] = {0, 0, 7, 0xe0};
    queue(ch, J2534_ISOTP, J2534_PAD, data, sizeof(data));
    TEST_ASSERT_EQUAL_INT(0, call());
    j2534_core_poll();
    fake_clock_advance_ms(1001);
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(0, read_message(ch));
    TEST_ASSERT_EQUAL_INT(J2534_TX_FAILED, res.message.rx_status);
}
TEST(periodic_messages_stop_and_clear) {
    uint32_t ch = connect_can(0);
    command(opendiag_Request_start_periodic_tag);
    opendiag_Periodic *p = &req.command.start_periodic;
    p->channel = ch;
    p->interval_ms = 10;
    p->has_message = true;
    p->message.protocol = J2534_CAN;
    p->message.data.size = 5;
    memcpy(p->message.data.bytes, "\0\0\x07\xdf\x55", 5);
    TEST_ASSERT_EQUAL_INT(0, call());
    uint32_t id = res.id;
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(1, fake_can_sent_count());
    fake_clock_advance_ms(10);
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(2, fake_can_sent_count());
    command(opendiag_Request_stop_periodic_tag);
    req.command.stop_periodic = (opendiag_Object){ch, id};
    TEST_ASSERT_EQUAL_INT(0, call());
    fake_clock_advance_ms(20);
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(2, fake_can_sent_count());
    TEST_ASSERT_EQUAL_INT(J2534_MSG_ID, call());
}
TEST(clear_tx_cancels_queued_message) {
    uint32_t ch = connect_can(0);
    queue(ch, J2534_CAN, 0, (uint8_t *)"\0\0\x07\xdf", 4);
    TEST_ASSERT_EQUAL_INT(0, call());
    command(opendiag_Request_ioctl_tag);
    req.command.ioctl.target = ch;
    req.command.ioctl.id = 7;
    TEST_ASSERT_EQUAL_INT(0, call());
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(0, fake_can_sent_count());
}
TEST(receive_overflow_is_reported_after_preserving_queued_messages) {
    uint32_t ch = connect_can(0);
    filter(ch, 1, 0, 0);
    const uint8_t data[8] = {0};
    /* More frames than the CAN ring holds, 40 bytes each at the most. */
    for (unsigned i = 0; i < J2534_RX_CAN_RING_BYTES / 40 + 20; i++) {
        fake_can_stage_stale(0x100, 8, data);
        j2534_core_poll();
    }
    TEST_ASSERT_EQUAL_INT(0, read_message(ch));
    fake_can_stage_stale(0x100, 8, data);
    j2534_core_poll();
    bool saw_overflow = false;
    while (read_message(ch) == J2534_OK)
        saw_overflow |= !!(res.message.rx_status & J2534_RX_OVERFLOW);
    TEST_ASSERT_TRUE(saw_overflow);
}
TEST(bytebus_crc_is_removed_and_checksum_disabled_is_preserved) {
    command(opendiag_Request_connect_tag);
    req.command.connect = (opendiag_Connect){.device = dev,
                                             .protocol = J2534_VPW,
                                             .baudrate = 10400,
                                             .connector = 1,
                                             .pins_count = 1,
                                             .pins = {2}};
    TEST_ASSERT_EQUAL_INT(0, call());
    uint32_t ch = res.id;
    filter(ch, 1, 0, 0);
    const uint8_t raw[] = {0x48, 0x6b, 0x10, 0x41, 0, 0xaa};
    fake_bus_stage_stale(FAKE_BUS_J1850_VPW, raw, sizeof(raw));
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(0, read_message(ch));
    TEST_ASSERT_EQUAL_INT(5, res.message.data.size);
    command(opendiag_Request_connect_tag);
    req.command.connect =
        (opendiag_Connect){.device = dev,
                           .protocol = J2534_ISO9141,
                           .flags = J2534_K_ONLY | J2534_CHECKSUM_DISABLED,
                           .baudrate = 10400,
                           .connector = 1,
                           .pins_count = 1,
                           .pins = {7}};
    TEST_ASSERT_EQUAL_INT(0, call());
    ch = res.id;
    filter(ch, 1, 0, 0);
    fake_bus_stage_stale(FAKE_BUS_KLINE, raw, sizeof(raw));
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(0, read_message(ch));
    TEST_ASSERT_EQUAL_INT(6, res.message.data.size);
}
TEST(voltage_request_cannot_drive_active_can_pins) {
    connect_can(0);
    command(opendiag_Request_voltage_tag);
    req.command.voltage = (opendiag_Voltage){dev, 1, 6, 12000};
    TEST_ASSERT_EQUAL_INT(J2534_PIN_IN_USE, call());
    TEST_ASSERT_FALSE(vif_any_pin_active());
    req.command.voltage.pin = 12;
    req.command.voltage.millivolts = 30000;
    TEST_ASSERT_EQUAL_INT(J2534_LIMIT, call());
    TEST_ASSERT_FALSE(vif_any_pin_active());
}

#if OPENDIAG_HW_LS_OBD_9
TEST(pin_9_ground_works_during_kline_and_is_released_on_close) {
    command(opendiag_Request_connect_tag);
    req.command.connect = (opendiag_Connect){.device = dev,
                                             .protocol = J2534_ISO9141,
                                             .baudrate = 10400,
                                             .connector = 1,
                                             .pins_count = 2,
                                             .pins = {7, 15}};
    TEST_ASSERT_EQUAL_INT(J2534_OK, call());
    command(opendiag_Request_voltage_tag);
    req.command.voltage = (opendiag_Voltage){dev, 1, 9, UINT32_MAX - 1};
    TEST_ASSERT_EQUAL_INT(J2534_OK, call());
    TEST_ASSERT_EQUAL_INT(J2534_OK, call());
    TEST_ASSERT_EQUAL_INT(1, fake_board_ls_state(9));
    req.command.voltage.millivolts = UINT32_MAX;
    TEST_ASSERT_EQUAL_INT(J2534_OK, call());
    TEST_ASSERT_EQUAL_INT(0, fake_board_ls_state(9));
    req.command.voltage.millivolts = UINT32_MAX - 1;
    TEST_ASSERT_EQUAL_INT(J2534_OK, call());
    command(opendiag_Request_close_tag);
    req.command.close.id = dev;
    TEST_ASSERT_EQUAL_INT(J2534_OK, call());
    TEST_ASSERT_EQUAL_INT(0, fake_board_ls_state(9));
    TEST_ASSERT_FALSE(vif_any_pin_active());
}

TEST(programming_voltage_keeps_pin_9_modes_interlocked) {
    command(opendiag_Request_voltage_tag);
    req.command.voltage = (opendiag_Voltage){dev, 1, 9, UINT32_MAX - 1};
    TEST_ASSERT_EQUAL_INT(J2534_OK, call());
    req.command.voltage.millivolts = 12000;
    TEST_ASSERT_EQUAL_INT(J2534_PIN_IN_USE, call());
    TEST_ASSERT_EQUAL_INT(1, fake_board_ls_state(9));
    req.command.voltage.millivolts = UINT32_MAX;
    TEST_ASSERT_EQUAL_INT(J2534_OK, call());
    req.command.voltage.millivolts = 12000;
    TEST_ASSERT_EQUAL_INT(J2534_OK, call());
    req.command.voltage.millivolts = UINT32_MAX - 1;
    TEST_ASSERT_EQUAL_INT(J2534_PIN_IN_USE, call());
    TEST_ASSERT_EQUAL_INT(1, fake_board_hs_state(9));
    TEST_ASSERT_EQUAL_INT(0, fake_board_ls_state(9));
    req.command.voltage.millivolts = UINT32_MAX;
    TEST_ASSERT_EQUAL_INT(J2534_OK, call());
    req.command.voltage.pin = 12;
    req.command.voltage.millivolts = 12000;
    TEST_ASSERT_EQUAL_INT(J2534_OK, call());
    req.command.voltage.pin = 9;
    req.command.voltage.millivolts = UINT32_MAX - 1;
    TEST_ASSERT_EQUAL_INT(J2534_OK, call());
    req.command.voltage.millivolts = UINT32_MAX;
    TEST_ASSERT_EQUAL_INT(J2534_OK, call());
    TEST_ASSERT_EQUAL_INT(0, fake_board_ls_state(9));
    TEST_ASSERT_EQUAL_INT(1, fake_board_hs_state(12));
    req.command.voltage.millivolts = 12000;
    TEST_ASSERT_EQUAL_INT(J2534_VOLTAGE_IN_USE, call());
}
#else
TEST(programming_voltage_rejects_pin_9_ground_without_the_hardware_mod) {
    command(opendiag_Request_voltage_tag);
    req.command.voltage = (opendiag_Voltage){dev, 1, 9, UINT32_MAX - 1};
    TEST_ASSERT_EQUAL_INT(J2534_PIN, call());
    TEST_ASSERT_EQUAL_INT(-1, fake_board_ls_state(9));
    TEST_ASSERT_FALSE(vif_any_pin_active());
}
#endif

TEST(programming_voltage_validates_each_pins_supported_modes) {
    command(opendiag_Request_voltage_tag);
    req.command.voltage = (opendiag_Voltage){dev, 1, 6, UINT32_MAX - 1};
    TEST_ASSERT_EQUAL_INT(J2534_PIN, call());
    req.command.voltage.pin = 15;
    req.command.voltage.millivolts = 12000;
    TEST_ASSERT_EQUAL_INT(J2534_PIN, call());
    req.command.voltage.millivolts = UINT32_MAX - 1;
    TEST_ASSERT_EQUAL_INT(J2534_OK, call());
    TEST_ASSERT_EQUAL_INT(1, fake_board_ls_state(15));
    req.command.voltage.millivolts = UINT32_MAX;
    TEST_ASSERT_EQUAL_INT(J2534_OK, call());
    TEST_ASSERT_EQUAL_INT(0, fake_board_ls_state(15));
    req.command.voltage.pin = 9;
    req.command.voltage.millivolts = 4999;
    TEST_ASSERT_EQUAL_INT(J2534_LIMIT, call());
    req.command.voltage.millivolts = 20001;
    TEST_ASSERT_EQUAL_INT(J2534_LIMIT, call());
    TEST_ASSERT_FALSE(vif_any_pin_active());
}

static uint32_t crc(const uint8_t *p, size_t n) {
    uint32_t v = 0xffffffff;
    while (n--) {
        v ^= *p++;
        for (unsigned i = 0; i < 8; i++)
            v = (v >> 1) ^ (0xedb88320u & (0u - (v & 1)));
    }
    return ~v;
}
static size_t frame(uint8_t *dst, unsigned op, unsigned flags, unsigned offset,
                    const uint8_t *data, unsigned len) {
    memset(dst, 0, 20 + len);
    memcpy(dst, "J253", 4);
    dst[4] = 1;
    dst[5] = op;
    dst[6] = flags;
    j2534_put32(dst + 8, 77);
    dst[12] = offset;
    dst[13] = offset >> 8;
    dst[14] = len;
    dst[15] = len >> 8;
    memcpy(dst + 16, data, len);
    j2534_put32(dst + 16 + len, crc(dst + 4, 12 + len));
    return 20 + len;
}
TEST(passthru_at_command_is_ignored_before_binary_request) {
    const uint8_t text[] = "AT VIF PASSTHRU\r";
    fake_port_reset();
    for (size_t i = 0; i < sizeof(text) - 1; i++) {
        j2534_frontend.feed(text + i, 1);
    }
    TEST_ASSERT_EQUAL_STRING("", fake_port_text(0));
    command(opendiag_Request_capabilities_tag);
    TEST_ASSERT_EQUAL_INT(0, wire_call());
    TEST_ASSERT_TRUE(res.has_capabilities);
}

TEST(startup_recovers_after_partial_binary_frame_timeout) {
    uint8_t partial[212];
    const uint8_t data[192] = {0};
    frame(partial, 0, 0, 0, data, sizeof(data));
    j2534_frontend.feed(partial, 17);
    const uint8_t text[] = "AT VIF PASSTHRU\r";
    j2534_frontend.feed(text, sizeof(text) - 1);
    fake_clock_advance_ms(2100);
    j2534_frontend.feed(text, sizeof(text) - 1);
    command(opendiag_Request_capabilities_tag);
    TEST_ASSERT_EQUAL_INT(0, wire_call());
    TEST_ASSERT_TRUE(res.has_capabilities);
}

TEST(wire_fragmentation_does_not_execute_until_final_fragment) {
    uint32_t ch = logical(connect_can(0), false);
    uint8_t data[260] = {0, 0, 7, 0xe0};
    queue(ch, J2534_ISOTP, J2534_PAD, data, sizeof(data));
    pb_ostream_t enc = pb_ostream_from_buffer(encoded, sizeof(encoded));
    TEST_ASSERT_TRUE(pb_encode(&enc, opendiag_Request_fields, &req));
    uint8_t f[212];
    size_t n = frame(f, 15, 1, 0, encoded, 192);
    fake_port_reset();
    for (size_t i = 0; i < n; i++)
        j2534_frontend.feed(f + i, 1);
    TEST_ASSERT_EQUAL_INT(20, fake_port_len(0));
    TEST_ASSERT_EQUAL_INT(0x84, (uint8_t)fake_port_text(0)[6]);
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(0, fake_can_sent_count());
    n = frame(f, 15, 0, 192, encoded + 192, enc.bytes_written - 192);
    j2534_frontend.feed(f, n);
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(1, fake_can_sent_count());
}
TEST(wire_crc_rejects_corrupt_command_and_resynchronizes) {
    uint8_t f[212];
    const uint8_t close[] = {0x1a, 2, 8, 0};
    size_t n = frame(f, 2, 0, 0, close, sizeof(close));
    f[n - 1] ^= 1;
    fake_port_reset();
    j2534_frontend.feed(f, n);
    TEST_ASSERT_EQUAL_INT(0, fake_port_len(0));
    const uint8_t caps[] = {0x0a, 0};
    n = frame(f, 0, 0, 0, caps, sizeof(caps));
    j2534_frontend.feed((const uint8_t *)"garbageJ", 8);
    j2534_frontend.feed(f, n);
    TEST_ASSERT_TRUE(fake_port_len(0) > 20);
}

static uint32_t wire_call(void) {
    pb_ostream_t enc = pb_ostream_from_buffer(encoded, sizeof(encoded));
    TEST_ASSERT_TRUE(pb_encode(&enc, opendiag_Request_fields, &req));
    unsigned op = req.which_command - 1;
    uint8_t f[212];
    size_t n = frame(f, op, 0, 0, encoded, enc.bytes_written);
    fake_port_reset();
    j2534_frontend.feed(f, n);
    size_t used = 0;
    for (;;) {
        const uint8_t *data = (const uint8_t *)fake_port_text(0);
        TEST_ASSERT_TRUE(fake_port_len(0) >= 20);
        unsigned len = data[14] | (unsigned)data[15] << 8;
        TEST_ASSERT_EQUAL_INT(used, data[12] | (unsigned)data[13] << 8);
        TEST_ASSERT_EQUAL_INT(20 + len, fake_port_len(0));
        TEST_ASSERT_EQUAL_INT(crc(data + 4, 12 + len),
                              j2534_u32(data + 16 + len));
        TEST_ASSERT_TRUE(used + len <= sizeof(reply));
        memcpy(reply + used, data + 16, len);
        used += len;
        if (!(data[6] & 1))
            break;
        n = frame(f, op, 2, used, encoded, 0);
        fake_port_reset();
        j2534_frontend.feed(f, n);
    }
    pb_istream_t input = pb_istream_from_buffer(reply, used);
    TEST_ASSERT_TRUE(pb_decode(&input, opendiag_Response_fields, &res));
    return res.status;
}
TEST(
    interleaved_logical_receptions_keep_their_own_buffers_and_flow_control_ids) {
    uint32_t one = logical(connect_can(0), false);
    req.command.logical_connect.local_address.bytes[3] = 0xe9;
    req.command.logical_connect.remote_address.bytes[3] = 0xe1;
    TEST_ASSERT_EQUAL_INT(0, call());
    uint32_t two = res.id;
    const uint8_t ff1[] = {0x10, 10, 1, 2, 3, 4, 5, 6},
                  ff2[] = {0x10, 10, 11, 12, 13, 14, 15, 16};
    const uint8_t cf1[] = {0x21, 7, 8, 9, 10, 0, 0, 0},
                  cf2[] = {0x21, 17, 18, 19, 20, 0, 0, 0};
    fake_can_stage_stale(0x7e8, 8, ff1);
    fake_can_stage_stale(0x7e9, 8, ff2);
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(2, fake_can_sent_count());
    TEST_ASSERT_EQUAL_INT(0x7e0, fake_can_sent(0)->id);
    TEST_ASSERT_EQUAL_INT(0x7e1, fake_can_sent(1)->id);
    TEST_ASSERT_EQUAL_INT(0, read_message(one));
    TEST_ASSERT_EQUAL_INT(J2534_START, res.message.rx_status);
    TEST_ASSERT_EQUAL_INT(0, read_message(two));
    TEST_ASSERT_EQUAL_INT(J2534_START, res.message.rx_status);
    fake_can_stage_stale(0x7e9, 8, cf2);
    fake_can_stage_stale(0x7e8, 8, cf1);
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(0, read_message(one));
    for (unsigned i = 0; i < 10; i++)
        TEST_ASSERT_EQUAL_INT(i + 1, res.message.data.bytes[i + 4]);
    TEST_ASSERT_EQUAL_INT(0, read_message(two));
    for (unsigned i = 0; i < 10; i++)
        TEST_ASSERT_EQUAL_INT(i + 11, res.message.data.bytes[i + 4]);
}

TEST(k_line_and_l_line_require_matching_resources_and_preserve_flags) {
    const uint32_t protocols[] = {J2534_ISO9141, J2534_ISO14230};
    for (unsigned index = 0; index < 2; index++) {
        for (unsigned k_only = 0; k_only < 2; k_only++) {
            command(opendiag_Request_connect_tag);
            req.command.connect = (opendiag_Connect){
                .device = dev,
                .protocol = protocols[index],
                .flags = J2534_CHECKSUM_DISABLED | (k_only ? J2534_K_ONLY : 0),
                .baudrate = 10400,
                .connector = 1,
                .pins_count = k_only ? 2 : 1,
                .pins = {7, 15},
            };
            TEST_ASSERT_EQUAL_INT(J2534_CONFLICT, call());
            req.command.connect.pins_count = k_only ? 1 : 2;
            TEST_ASSERT_EQUAL_INT(0, call());
            uint32_t channel = res.id;
            uint32_t value = 99;
            TEST_ASSERT_EQUAL_INT(
                0, vif_bus_param_get(VIF_OWNER_LINK, VIF_BUS_KLINE,
                                     BUS_P_K_LINE_ONLY, &value));
            TEST_ASSERT_EQUAL_INT(k_only, value);
            command(opendiag_Request_disconnect_tag);
            req.command.disconnect.id = channel;
            TEST_ASSERT_EQUAL_INT(0, call());
        }
    }
}

static uint32_t hds_channel(bool checksum) {
    command(opendiag_Request_connect_tag);
    req.command.connect =
        (opendiag_Connect){.device = dev,
                           .protocol = J2534_ISO9141,
                           .flags = checksum ? 0 : J2534_CHECKSUM_DISABLED,
                           .baudrate = 10400,
                           .connector = 1,
                           .pins_count = 2,
                           .pins = {7, 15}};
    TEST_ASSERT_EQUAL_INT(0, call());
    return res.id;
}

static void hds_init(uint32_t channel, size_t length, bool no_response) {
    command(opendiag_Request_fast_init_tag);
    req.command.fast_init.channel = channel;
    req.command.fast_init.no_response = no_response;
    req.command.fast_init.data.size = length;
    memset(req.command.fast_init.data.bytes, 0x55, length);
}

TEST(j2534_fast_init_advertises_capacity_and_bypasses_filters_for_first_reply) {
    command(opendiag_Request_capabilities_tag);
    TEST_ASSERT_EQUAL_INT(0, call());
    TEST_ASSERT_EQUAL_INT(260, res.capabilities.fast_init_max_data);
    uint32_t ch = hds_channel(false);
    const uint8_t reply[] = {0x10, 0x02};
    fake_bus_kline_init_reply(reply, sizeof(reply), 123456);
    hds_init(ch, 260, false);
    req.command.fast_init.tx_flags = 0x200;
    TEST_ASSERT_EQUAL_INT(0, call());
    TEST_ASSERT_TRUE(res.has_message);
    TEST_ASSERT_EQUAL_INT(2, res.message.data.size);
    TEST_ASSERT_EQUAL_MEM(reply, res.message.data.bytes, 2);
    TEST_ASSERT_EQUAL_INT(123456, res.message.timestamp_us);
    const bus_init_t *init = fake_bus_kline_last_init();
    TEST_ASSERT_TRUE(init->raw_response);
    TEST_ASSERT_EQUAL_INT(260, init->msg_len);
    TEST_ASSERT_EQUAL_INT(BUS_TX_WAIT_P3_MIN_ONLY, init->tx_flags);
    TEST_ASSERT_EQUAL_INT(J2534_EMPTY, read_message(ch));
}

TEST(j2534_fast_init_checksum_and_invalid_request_have_correct_boundaries) {
    uint32_t ch = hds_channel(true);
    const uint8_t reply[] = {0x12, 0x34, 0x46};
    fake_bus_kline_init_reply(reply, sizeof(reply), 42);
    hds_init(ch, 260, false);
    TEST_ASSERT_EQUAL_INT(J2534_MSG, call());
    TEST_ASSERT_EQUAL_INT(0, fake_bus_sync_count());
    hds_init(ch, 259, false);
    TEST_ASSERT_EQUAL_INT(0, call());
    TEST_ASSERT_EQUAL_INT(2, res.message.data.size);
    TEST_ASSERT_EQUAL_MEM(reply, res.message.data.bytes, 2);
    hds_init(ch, 1, true);
    req.command.fast_init.tx_flags = 0x100;
    TEST_ASSERT_EQUAL_INT(J2534_MSG, call());
    TEST_ASSERT_EQUAL_INT(1, fake_bus_sync_count());
}

TEST(j2534_fast_init_optional_io_and_bus_errors) {
    uint32_t ch = hds_channel(false);
    hds_init(ch, 0, true);
    TEST_ASSERT_EQUAL_INT(0, call());
    TEST_ASSERT_FALSE(res.has_message);
    TEST_ASSERT_TRUE(fake_bus_kline_last_init()->no_response);
    TEST_ASSERT_EQUAL_INT(0, fake_bus_kline_last_init()->msg_len);
    fake_bus_kline_connect_result(BUS_ERR_ECHO);
    hds_init(ch, 1, false);
    TEST_ASSERT_EQUAL_INT(J2534_FAILED, call());
    TEST_ASSERT_FALSE(res.has_message);
    fake_bus_kline_connect_result(BUS_ERR_INIT);
    TEST_ASSERT_EQUAL_INT(J2534_INIT, call());
}

TEST(j2534_fast_init_drains_pending_tx_and_stops_on_tx_failure) {
    uint32_t ch = hds_channel(false);
    const uint8_t pid00[] = {0x68, 0x6a, 0xf1, 1, 0, 0xc4};
    queue(ch, J2534_ISO9141, 0x200, pid00, sizeof(pid00));
    TEST_ASSERT_EQUAL_INT(0, call());
    hds_init(ch, 0, true);
    TEST_ASSERT_EQUAL_INT(0, call());
    TEST_ASSERT_EQUAL_INT(1, fake_bus_sent_count(FAKE_BUS_KLINE));
    TEST_ASSERT_EQUAL_INT(1, fake_bus_sync_count());
    TEST_ASSERT_EQUAL_INT(0, read_message(ch));
    TEST_ASSERT_EQUAL_INT(J2534_TX_SUCCESS, res.message.rx_status);
    queue(ch, J2534_ISO9141, 0x200, pid00, sizeof(pid00));
    TEST_ASSERT_EQUAL_INT(0, call());
    fake_bus_fail_next_send(FAKE_BUS_KLINE);
    hds_init(ch, 0, true);
    TEST_ASSERT_EQUAL_INT(J2534_TIMEOUT, call());
    TEST_ASSERT_EQUAL_INT(1, fake_bus_sync_count());
    TEST_ASSERT_EQUAL_INT(0, read_message(ch));
    TEST_ASSERT_EQUAL_INT(J2534_TX_FAILED, res.message.rx_status);
}

TEST(j2534_native_filter_still_rejects_hds_legacy_tx_flags) {
    uint32_t ch = hds_channel(false);
    command(opendiag_Request_start_filter_tag);
    req.command.start_filter =
        (opendiag_Filter){.channel = ch, .type = 1, .flags = 0x200};
    req.command.start_filter.mask.size = req.command.start_filter.pattern.size =
        1;
    TEST_ASSERT_EQUAL_INT(J2534_MSG, call());
}

static j2534_repeat_setup_t repeat_setup(uint32_t protocol,
                                         uint32_t condition) {
    j2534_repeat_setup_t setup = {
        .interval_ms = 20,
        .condition = condition,
        .message = {.protocol = protocol,
                    .len = 5,
                    .data = {0x68, 0x6a, 0xf1, 1, 0}},
        .mask = {.protocol = protocol, .len = 1, .data = {0xff}},
        .pattern = {.protocol = protocol, .len = 1, .data = {0x48}},
    };
    return setup;
}

static uint32_t start_repeat(uint32_t channel, j2534_repeat_setup_t *setup) {
    uint32_t id = 0;
    TEST_ASSERT_EQUAL_INT(0, j2534_core_repeat_start(channel, setup, &id));
    TEST_ASSERT_TRUE(id != 0);
    return id;
}

static bool repeat_active(uint32_t channel, uint32_t id) {
    bool active = false;
    TEST_ASSERT_EQUAL_INT(0, j2534_core_repeat_query(channel, id, &active));
    return active;
}

TEST(repeat_matching_precedes_filters_and_preserves_terminating_response) {
    uint32_t channel = hds_channel(true);
    j2534_repeat_setup_t setup = repeat_setup(J2534_ISO9141, 0);
    uint32_t id = start_repeat(channel, &setup);
    j2534_core_poll();
    filter(channel, 1, 0, 0);
    fake_clock_advance_ms(1);
    const uint8_t data[] = {0x48, 0x6b, 0x10, 0x41, 0, 4};
    fake_bus_stage_stale(FAKE_BUS_KLINE, data, sizeof(data));
    j2534_core_poll();
    TEST_ASSERT_FALSE(repeat_active(channel, id));
    TEST_ASSERT_EQUAL_INT(0, read_message(channel));
    TEST_ASSERT_EQUAL_INT(sizeof(data) - 1, res.message.data.size);
    TEST_ASSERT_EQUAL_MEM(data, res.message.data.bytes, sizeof(data) - 1);
    fake_clock_advance_ms(100);
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(1, fake_bus_sent_count(FAKE_BUS_KLINE));
    TEST_ASSERT_EQUAL_INT(0, j2534_core_repeat_stop(channel, id));
    TEST_ASSERT_EQUAL_INT(J2534_MSG_ID, j2534_core_repeat_stop(channel, id));
}

TEST(repeat_works_without_pass_filters_and_while_stops_in_silence) {
    uint32_t channel = hds_channel(false);
    j2534_repeat_setup_t setup = repeat_setup(J2534_ISO9141, 1);
    uint32_t id = start_repeat(channel, &setup);
    j2534_core_poll();
    fake_clock_advance_ms(21);
    j2534_core_poll();
    TEST_ASSERT_FALSE(repeat_active(channel, id));
    TEST_ASSERT_EQUAL_INT(1, fake_bus_sent_count(FAKE_BUS_KLINE));
    setup.condition = 0;
    id = start_repeat(channel, &setup);
    j2534_core_poll();
    fake_clock_advance_ms(1);
    const uint8_t response[] = {0x48, 0x6b, 0x10, 0xc3};
    fake_bus_stage_stale(FAKE_BUS_KLINE, response, sizeof(response));
    j2534_core_poll();
    TEST_ASSERT_FALSE(repeat_active(channel, id));
    TEST_ASSERT_EQUAL_INT(J2534_EMPTY, read_message(channel));
}

TEST(repeat_uses_end_relative_interval_and_copies_caller_storage) {
    uint32_t channel = hds_channel(false);
    j2534_repeat_setup_t setup = repeat_setup(J2534_ISO9141, 0);
    start_repeat(channel, &setup);
    memset(&setup, 0, sizeof(setup));
    fake_bus_send_duration(FAKE_BUS_KLINE, 7);
    j2534_core_poll();
    fake_clock_advance_ms(19);
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(1, fake_bus_sent_count(FAKE_BUS_KLINE));
    fake_clock_advance_ms(2);
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(2, fake_bus_sent_count(FAKE_BUS_KLINE));
    size_t len = 0;
    const uint8_t *sent = fake_bus_sent(FAKE_BUS_KLINE, 1, &len);
    TEST_ASSERT_EQUAL_INT(0x68, sent[0]);
    TEST_ASSERT_EQUAL_INT(5, len);
}

TEST(repeat_ignores_tx_loopback_for_both_conditions) {
    uint32_t channel = hds_channel(false);
    j2534_repeat_setup_t setup = repeat_setup(J2534_ISO9141, 0);
    uint32_t until = start_repeat(channel, &setup);
    setup.condition = 1;
    uint32_t while_id = start_repeat(channel, &setup);
    const uint8_t response[] = {0x48, 0x6b, 0x10, 0xc3};
    fake_bus_stage_response_status(FAKE_BUS_KLINE, response, sizeof(response),
                                   1, BUS_RX_TX_MSG_TYPE);
    j2534_core_poll();
    fake_clock_advance_ms(1);
    j2534_core_poll();
    TEST_ASSERT_TRUE(repeat_active(channel, until));
    fake_clock_advance_ms(21);
    j2534_core_poll();
    TEST_ASSERT_FALSE(repeat_active(channel, while_id));
}

TEST(pending_repeat_can_be_stopped_without_transmitting) {
    uint32_t channel = hds_channel(false);
    j2534_repeat_setup_t setup = repeat_setup(J2534_ISO9141, 0);
    uint32_t id = start_repeat(channel, &setup);
    fake_bus_tx_hold(true);
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(0, j2534_core_repeat_stop(channel, id));
    fake_bus_tx_hold(false);
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(0, fake_bus_sent_count(FAKE_BUS_KLINE));
}

TEST(response_cancels_a_repeat_waiting_for_bus_admission) {
    uint32_t channel = hds_channel(false);
    j2534_repeat_setup_t setup = repeat_setup(J2534_ISO9141, 0);
    uint32_t id = start_repeat(channel, &setup);
    fake_bus_tx_hold(true);
    j2534_core_poll();
    fake_clock_advance_ms(1);
    const uint8_t response[] = {0x48, 0x6b, 0x10, 0xc3};
    fake_bus_stage_stale(FAKE_BUS_KLINE, response, sizeof(response));
    /* Let admission race the core's next receive drain. */
    fake_bus_tx_hold(false);
    j2534_core_poll();
    TEST_ASSERT_FALSE(repeat_active(channel, id));
    TEST_ASSERT_EQUAL_INT(0, fake_bus_sent_count(FAKE_BUS_KLINE));
}

TEST(repeat_prioritizes_due_jobs_over_ordinary_messages_without_starvation) {
    uint32_t channel = hds_channel(false);
    j2534_repeat_setup_t setup = repeat_setup(J2534_ISO9141, 0);
    uint32_t first = start_repeat(channel, &setup);
    setup.message.data[4] = 1;
    uint32_t second = start_repeat(channel, &setup);
    const uint8_t ordinary[] = {0x68, 0x6a, 0xf1, 1, 2};
    queue(channel, J2534_ISO9141, 0, ordinary, sizeof(ordinary));
    TEST_ASSERT_EQUAL_INT(0, call());
    fake_bus_send_duration(FAKE_BUS_KLINE, 25);
    j2534_core_poll();
    j2534_core_poll();
    size_t len;
    TEST_ASSERT_EQUAL_INT(0, fake_bus_sent(FAKE_BUS_KLINE, 0, &len)[4]);
    TEST_ASSERT_EQUAL_INT(1, fake_bus_sent(FAKE_BUS_KLINE, 1, &len)[4]);
    TEST_ASSERT_EQUAL_INT(0, j2534_core_repeat_stop(channel, first));
    TEST_ASSERT_EQUAL_INT(0, j2534_core_repeat_stop(channel, second));
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(2, fake_bus_sent(FAKE_BUS_KLINE, 2, &len)[4]);
}

TEST(clear_periodics_does_not_clear_repeat_ids_or_pending_repeat) {
    uint32_t channel = hds_channel(false);
    j2534_repeat_setup_t setup = repeat_setup(J2534_ISO9141, 0);
    uint32_t id = start_repeat(channel, &setup);
    fake_bus_tx_hold(true);
    j2534_core_poll();
    command(opendiag_Request_ioctl_tag);
    req.command.ioctl =
        (opendiag_Ioctl){.target = channel, .id = BUS_IOCTL_CLEAR_PERIODIC};
    TEST_ASSERT_EQUAL_INT(0, call());
    fake_bus_tx_hold(false);
    j2534_core_poll();
    TEST_ASSERT_TRUE(repeat_active(channel, id));
    TEST_ASSERT_EQUAL_INT(1, fake_bus_sent_count(FAKE_BUS_KLINE));
}

TEST(repeat_can_and_isotp_use_independent_jobs_and_native_framing) {
    uint32_t physical = connect_can(0);
    uint32_t channel = logical(physical, false);
    j2534_repeat_setup_t setup = repeat_setup(J2534_ISOTP, 0);
    memcpy(setup.message.data, "\0\0\x07\xe0\x01", 5);
    setup.mask.data[0] = 0;
    setup.pattern.data[0] = 0;
    uint32_t logical_id = start_repeat(channel, &setup);
    setup.message.protocol = setup.mask.protocol = setup.pattern.protocol =
        J2534_CAN;
    uint32_t physical_id = start_repeat(physical, &setup);
    j2534_core_poll();
    j2534_core_poll();
    const struct can_frame *frame = fake_can_sent(0);
    TEST_ASSERT_NOT_NULL(frame);
    TEST_ASSERT_EQUAL_INT(0x7e0, frame->id);
    TEST_ASSERT_EQUAL_INT(1, frame->data[0]);
    fake_clock_advance_ms(1);
    const uint8_t response[] = {1, 0x41};
    fake_can_stage_stale(0x7e8, sizeof(response), response);
    j2534_core_poll();
    TEST_ASSERT_FALSE(repeat_active(channel, logical_id));
    TEST_ASSERT_FALSE(repeat_active(physical, physical_id));
}

TEST(repeat_validates_shapes_and_retains_quota_until_stop) {
    uint32_t channel = hds_channel(false);
    j2534_repeat_setup_t setup = repeat_setup(J2534_ISO9141, 0);
    uint32_t id = 0;
    setup.interval_ms = 4;
    TEST_ASSERT_EQUAL_INT(J2534_INTERVAL,
                          j2534_core_repeat_start(channel, &setup, &id));
    setup.interval_ms = 20;
    setup.condition = 2;
    TEST_ASSERT_EQUAL_INT(J2534_VALUE,
                          j2534_core_repeat_start(channel, &setup, &id));
    setup.condition = 0;
    setup.pattern.len = 2;
    TEST_ASSERT_EQUAL_INT(J2534_MSG,
                          j2534_core_repeat_start(channel, &setup, &id));
    setup.pattern.len = 1;
    for (unsigned i = 0; i < J2534_REPEAT_MAX; i++)
        id = start_repeat(channel, &setup);
    TEST_ASSERT_EQUAL_INT(J2534_LIMIT,
                          j2534_core_repeat_start(channel, &setup, &id));
    TEST_ASSERT_EQUAL_INT(0, j2534_core_repeat_stop(channel, id));
    start_repeat(channel, &setup);
}

TEST(isotp_accepts_flow_control_after_tx_end_before_worker_returns) {
    uint32_t physical = connect_can(0);
    uint32_t channel = logical(physical, false);
    const uint8_t request[] = {0, 0, 7, 0xe0, 1, 2, 3, 4, 5, 6, 7, 8};
    queue(channel, J2534_ISOTP, J2534_PAD, request, sizeof(request));
    TEST_ASSERT_EQUAL_INT(0, call());
    fake_bus_tx_hold_completion(true);
    j2534_core_poll();
    const uint8_t flow[] = {0x30, 0, 0};
    fake_can_stage_stale(0x7e8, sizeof(flow), flow);
    j2534_core_poll();
    fake_bus_tx_hold_completion(false);
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(2, fake_can_sent_count());
    TEST_ASSERT_EQUAL_INT(0x21, fake_can_sent(1)->data[0]);
}

TEST(while_response_window_is_preserved_across_delayed_worker_completion) {
    uint32_t channel = hds_channel(false);
    j2534_repeat_setup_t setup = repeat_setup(J2534_ISO9141, 1);
    uint32_t id = start_repeat(channel, &setup);
    fake_bus_tx_hold_completion(true);
    j2534_core_poll();
    fake_clock_advance_ms(10);
    const uint8_t response[] = {0x48, 0x6b, 0x10, 0xc3};
    fake_bus_stage_stale(FAKE_BUS_KLINE, response, sizeof(response));
    j2534_core_poll();
    fake_clock_advance_ms(15);
    fake_bus_stage_stale(FAKE_BUS_KLINE, response, sizeof(response));
    j2534_core_poll();
    TEST_ASSERT_TRUE(repeat_active(channel, id));
    fake_bus_tx_hold_completion(false);
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(2, fake_bus_sent_count(FAKE_BUS_KLINE));
}

TEST(stopped_repeat_completion_cannot_change_a_new_job_in_the_reused_slot) {
    uint32_t channel = hds_channel(false);
    j2534_repeat_setup_t setup = repeat_setup(J2534_ISO9141, 0);
    uint32_t old_id = start_repeat(channel, &setup);
    fake_bus_tx_hold_completion(true);
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(0, j2534_core_repeat_stop(channel, old_id));
    uint32_t new_id = start_repeat(channel, &setup);
    TEST_ASSERT_TRUE(old_id != new_id);
    fake_bus_tx_hold_completion(false);
    j2534_core_poll();
    TEST_ASSERT_TRUE(repeat_active(channel, new_id));
    TEST_ASSERT_EQUAL_INT(2, fake_bus_sent_count(FAKE_BUS_KLINE));
}

TEST(clear_tx_keeps_a_late_completion_from_clearing_new_ordinary_data) {
    uint32_t channel = hds_channel(false);
    const uint8_t first[] = {0x68, 0x6a, 0xf1, 1, 0};
    queue(channel, J2534_ISO9141, 0, first, sizeof(first));
    TEST_ASSERT_EQUAL_INT(0, call());
    fake_bus_tx_hold_completion(true);
    j2534_core_poll();
    command(opendiag_Request_ioctl_tag);
    req.command.ioctl =
        (opendiag_Ioctl){.target = channel, .id = BUS_IOCTL_CLEAR_TX_QUEUE};
    TEST_ASSERT_EQUAL_INT(0, call());
    const uint8_t second[] = {0x68, 0x6a, 0xf1, 1, 1};
    queue(channel, J2534_ISO9141, 0, second, sizeof(second));
    TEST_ASSERT_EQUAL_INT(0, call());
    fake_bus_tx_hold_completion(false);
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(2, fake_bus_sent_count(FAKE_BUS_KLINE));
    size_t len;
    TEST_ASSERT_EQUAL_MEM(second, fake_bus_sent(FAKE_BUS_KLINE, 1, &len),
                          sizeof(second));
}

TEST(fast_init_joins_an_already_submitted_packet_without_sending_it_twice) {
    uint32_t channel = hds_channel(false);
    const uint8_t data[] = {0x68, 0x6a, 0xf1, 1, 0};
    queue(channel, J2534_ISO9141, 0, data, sizeof(data));
    TEST_ASSERT_EQUAL_INT(0, call());
    fake_bus_tx_hold_completion(true);
    j2534_core_poll();
    fake_bus_tx_hold_completion(false);
    hds_init(channel, 0, true);
    TEST_ASSERT_EQUAL_INT(0, call());
    TEST_ASSERT_EQUAL_INT(1, fake_bus_sent_count(FAKE_BUS_KLINE));
    TEST_ASSERT_EQUAL_INT(1, fake_bus_sync_count());
}

TEST(clear_rx_still_applies_repeat_conditions_to_removed_responses) {
    uint32_t channel = hds_channel(false);
    j2534_repeat_setup_t setup = repeat_setup(J2534_ISO9141, 0);
    uint32_t id = start_repeat(channel, &setup);
    j2534_core_poll();
    fake_clock_advance_ms(1);
    const uint8_t data[] = {0x48, 0x6b, 0x10, 0xc3};
    fake_bus_stage_stale(FAKE_BUS_KLINE, data, sizeof(data));
    command(opendiag_Request_ioctl_tag);
    req.command.ioctl =
        (opendiag_Ioctl){.target = channel, .id = BUS_IOCTL_CLEAR_RX_QUEUE};
    TEST_ASSERT_EQUAL_INT(0, call());
    TEST_ASSERT_FALSE(repeat_active(channel, id));
    TEST_ASSERT_EQUAL_INT(J2534_EMPTY, read_message(channel));
}

TEST(rx_loss_and_tx_failure_stop_repeats_without_releasing_ids) {
    uint32_t channel = hds_channel(false);
    j2534_repeat_setup_t setup = repeat_setup(J2534_ISO9141, 0);
    uint32_t failed = start_repeat(channel, &setup);
    fake_bus_fail_next_send(FAKE_BUS_KLINE);
    j2534_core_poll();
    TEST_ASSERT_FALSE(repeat_active(channel, failed));
    uint32_t lost = start_repeat(channel, &setup);
    const uint8_t data[] = {0x49, 0x6b, 0x10, 0xc4};
    fake_bus_stage_response_status(FAKE_BUS_KLINE, data, sizeof(data), 1,
                                   BUS_RX_BUFFER_OVERFLOW);
    j2534_core_poll();
    fake_clock_advance_ms(1);
    j2534_core_poll();
    TEST_ASSERT_FALSE(repeat_active(channel, lost));
    TEST_ASSERT_EQUAL_INT(0, j2534_core_repeat_stop(channel, failed));
    TEST_ASSERT_EQUAL_INT(0, j2534_core_repeat_stop(channel, lost));
}

TEST(repeat_j1850_uses_the_same_scheduler_and_receive_conditions) {
    for (unsigned protocol = J2534_VPW; protocol <= J2534_PWM; protocol++) {
        command(opendiag_Request_connect_tag);
        req.command.connect = (opendiag_Connect){
            .device = dev,
            .protocol = protocol,
            .baudrate = protocol == J2534_PWM ? 41600 : 10400,
            .connector = 1,
            .pins_count = protocol == J2534_PWM ? 2 : 1,
            .pins = {2, 10},
        };
        TEST_ASSERT_EQUAL_INT(0, call());
        uint32_t channel = res.id;
        j2534_repeat_setup_t setup = repeat_setup(protocol, 0);
        uint32_t id = start_repeat(channel, &setup);
        j2534_core_poll();
        fake_clock_advance_ms(1);
        const uint8_t response[] = {0x48, 0x6b, 0x10, 0xc3};
        fake_bus_id_t bus =
            protocol == J2534_PWM ? FAKE_BUS_J1850_PWM : FAKE_BUS_J1850_VPW;
        fake_bus_stage_stale(bus, response, sizeof(response));
        j2534_core_poll();
        TEST_ASSERT_FALSE(repeat_active(channel, id));
        TEST_ASSERT_EQUAL_INT(1, fake_bus_sent_count(bus));
        command(opendiag_Request_disconnect_tag);
        req.command.disconnect.id = channel;
        TEST_ASSERT_EQUAL_INT(0, call());
    }
}

TEST(repeat_can_29bit_masks_are_bit_patterns_not_transmit_identifiers) {
    uint32_t channel = connect_can(J2534_29BIT);
    j2534_repeat_setup_t setup = repeat_setup(J2534_CAN, 0);
    setup.message.flags = setup.mask.flags = setup.pattern.flags = J2534_29BIT;
    memcpy(setup.message.data, "\x18\xdb\x33\xf1\x01", 5);
    setup.mask.len = setup.pattern.len = 4;
    memset(setup.mask.data, 0xff, 4);
    memcpy(setup.pattern.data, "\x18\xda\xf1\x10", 4);
    uint32_t id = start_repeat(channel, &setup);
    j2534_core_poll();
    fake_clock_advance_ms(1);
    const uint8_t response[] = {0x41};
    fake_can_stage_stale(CAN_EFF_FLAG | 0x18daf110, sizeof(response), response);
    j2534_core_poll();
    TEST_ASSERT_FALSE(repeat_active(channel, id));
}

TEST(
    repeat_isotp_extended_address_uses_single_frame_without_mutating_channel_tx) {
    uint32_t physical = connect_can(0);
    uint32_t channel = logical(physical, true);
    j2534_repeat_setup_t setup = repeat_setup(J2534_ISOTP, 0);
    setup.message.flags = J2534_ADDR | J2534_PAD;
    setup.mask.flags = setup.pattern.flags = J2534_ADDR;
    setup.message.len = 6;
    memcpy(setup.message.data, "\0\0\x07\xe0\x10\x01", 6);
    setup.mask.data[0] = setup.pattern.data[0] = 0;
    uint32_t id = start_repeat(channel, &setup);
    j2534_core_poll();
    const struct can_frame *frame = fake_can_sent(0);
    TEST_ASSERT_EQUAL_INT(0x10, frame->data[0]);
    TEST_ASSERT_EQUAL_INT(1, frame->data[1]);
    fake_clock_advance_ms(1);
    const uint8_t response[] = {0xf1, 1, 0x41};
    fake_can_stage_stale(0x7e8, sizeof(response), response);
    j2534_core_poll();
    TEST_ASSERT_FALSE(repeat_active(channel, id));
}

static uint32_t logical_status(uint32_t physical, uint8_t local_last,
                               uint8_t remote_last, bool legacy) {
    command(opendiag_Request_logical_connect_tag);
    opendiag_LogicalConnect *c = &req.command.logical_connect;
    const uint8_t local[4] = {0, 0, 0x07, local_last};
    const uint8_t remote[4] = {0, 0, 0x07, remote_last};
    c->physical = physical;
    c->protocol = J2534_ISOTP;
    c->local_flags = 0;
    c->remote_flags = J2534_PAD;
    c->legacy_channel = legacy;
    c->local_address.size = c->remote_address.size = 4;
    memcpy(c->local_address.bytes, local, sizeof(local));
    memcpy(c->remote_address.bytes, remote, sizeof(remote));
    return call();
}

static uint32_t logical_at(uint32_t physical, uint8_t local_last,
                           uint8_t remote_last, bool legacy) {
    TEST_ASSERT_EQUAL_INT(0,
                          logical_status(physical, local_last, remote_last,
                                         legacy));
    return res.id;
}

static uint32_t kwp_channel(void) {
    command(opendiag_Request_connect_tag);
    req.command.connect = (opendiag_Connect){.device = dev,
                                             .protocol = J2534_ISO14230,
                                             .baudrate = 10400,
                                             .connector = 1,
                                             .pins_count = 2,
                                             .pins = {7, 15}};
    TEST_ASSERT_EQUAL_INT(0, call());
    return res.id;
}

TEST(logical_table_limit_is_reported_and_released_by_disconnect) {
    uint32_t physical = connect_can(0);
    uint32_t first = logical_at(physical, 0xe8, 0xe0, false);
    logical_at(physical, 0xe9, 0xe1, false);
    TEST_ASSERT_EQUAL_INT(J2534_LIMIT,
                          logical_status(physical, 0xea, 0xe2, false));
    command(opendiag_Request_logical_disconnect_tag);
    req.command.logical_disconnect.id = first;
    TEST_ASSERT_EQUAL_INT(0, call());
    TEST_ASSERT_TRUE(logical_at(physical, 0xea, 0xe2, false) != 0);
}

TEST(pass_filter_mismatch_is_skipped_before_a_later_match) {
    uint32_t ch = connect_can(0);
    const uint8_t data[] = {1, 2, 3};
    filter(ch, 1, 0xff, 0x01);
    fake_can_stage_stale(0x7e8, 3, data);
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(J2534_EMPTY, read_message(ch));
    filter(ch, 1, 0, 0);
    fake_can_stage_stale(0x7e8, 3, data);
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(0, read_message(ch));
    TEST_ASSERT_EQUAL_INT(7, res.message.data.size);
    const uint8_t expect[] = {0, 0, 7, 0xe8, 1, 2, 3};
    TEST_ASSERT_EQUAL_MEM(expect, res.message.data.bytes, sizeof(expect));
}

TEST(empty_can_queue_message_is_rejected_without_transmitting) {
    uint32_t ch = connect_can(0);
    const uint8_t none[1] = {0};
    queue(ch, J2534_CAN, 0, none, 0);
    TEST_ASSERT_EQUAL_INT(J2534_MSG, call());
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(0, fake_can_sent_count());
    TEST_ASSERT_EQUAL_INT(J2534_EMPTY, read_message(ch));
}

TEST(logical_periodic_payload_is_limited_to_a_single_frame) {
    uint32_t ch = logical_at(connect_can(0), 0xe8, 0xe0, false);
    command(opendiag_Request_start_periodic_tag);
    opendiag_Periodic *p = &req.command.start_periodic;
    const uint8_t twelve[12] = {0, 0, 7, 0xe0, 1, 2, 3, 4, 5, 6, 7, 8};
    p->channel = ch;
    p->interval_ms = 10;
    p->has_message = true;
    p->message.protocol = J2534_ISOTP;
    p->message.handle = 9;
    p->message.data.size = sizeof(twelve);
    memcpy(p->message.data.bytes, twelve, sizeof(twelve));
    TEST_ASSERT_EQUAL_INT(J2534_MSG, call());
    p->message.data.size = 11;
    TEST_ASSERT_EQUAL_INT(0, call());
    uint32_t id = res.id;
    command(opendiag_Request_stop_periodic_tag);
    req.command.stop_periodic = (opendiag_Object){ch, id};
    TEST_ASSERT_EQUAL_INT(0, call());
}

TEST(logical_queue_checks_target_and_addressing_before_queueing) {
    uint32_t ch = logical_at(connect_can(0), 0xe8, 0xe0, false);
    const uint8_t wrong[12] = {0, 0, 7, 0xe1, 1, 2, 3, 4, 5, 6, 7, 8};
    queue(ch, J2534_ISOTP, J2534_PAD, wrong, sizeof(wrong));
    TEST_ASSERT_EQUAL_INT(J2534_MSG_NOT_ALLOWED, call());
    const uint8_t extended[] = {0, 0, 7, 0xe0, 1, 2};
    queue(ch, J2534_ISOTP, J2534_ADDR, extended, sizeof(extended));
    TEST_ASSERT_EQUAL_INT(J2534_MSG_NOT_ALLOWED, call());
    const uint8_t right[12] = {0, 0, 7, 0xe0, 1, 2, 3, 4, 5, 6, 7, 8};
    queue(ch, J2534_ISOTP, J2534_PAD, right, sizeof(right));
    TEST_ASSERT_EQUAL_INT(0, call());
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(1, fake_can_sent_count());
    TEST_ASSERT_EQUAL_INT(0x10, fake_can_sent(0)->data[0]);
}

TEST(pwm_rejects_short_and_foreign_node_frames_before_transmit) {
    command(opendiag_Request_connect_tag);
    req.command.connect = (opendiag_Connect){.device = dev,
                                             .protocol = J2534_PWM,
                                             .baudrate = 41600,
                                             .connector = 1,
                                             .pins_count = 2,
                                             .pins = {2, 10}};
    TEST_ASSERT_EQUAL_INT(0, call());
    uint32_t ch = res.id;
    TEST_ASSERT_EQUAL_INT(0,
                          vif_bus_param_set(VIF_OWNER_LINK, VIF_BUS_J1850_PWM,
                                            BUS_P_NODE_ADDRESS, 0x11));
    const uint8_t short_msg[] = {0x61, 0x6a};
    queue(ch, J2534_PWM, 0, short_msg, sizeof(short_msg));
    TEST_ASSERT_EQUAL_INT(J2534_MSG, call());
    const uint8_t foreign[] = {0x61, 0x6a, 0x12, 0x01};
    queue(ch, J2534_PWM, 0, foreign, sizeof(foreign));
    TEST_ASSERT_EQUAL_INT(J2534_MSG, call());
    const uint8_t own[] = {0x61, 0x6a, 0x11, 0x01};
    queue(ch, J2534_PWM, 0, own, sizeof(own));
    TEST_ASSERT_EQUAL_INT(0, call());
    j2534_core_poll();
    size_t len = 0;
    const uint8_t *sent = fake_bus_sent(FAKE_BUS_J1850_PWM, 0, &len);
    TEST_ASSERT_EQUAL_INT(1, fake_bus_sent_count(FAKE_BUS_J1850_PWM));
    TEST_ASSERT_EQUAL_INT(sizeof(own), len);
    TEST_ASSERT_EQUAL_MEM(own, sent, sizeof(own));
}

TEST(vpw_rejects_flagged_and_oversize_frames_and_accepts_eleven_bytes) {
    command(opendiag_Request_connect_tag);
    req.command.connect = (opendiag_Connect){.device = dev,
                                             .protocol = J2534_VPW,
                                             .baudrate = 10400,
                                             .connector = 1,
                                             .pins_count = 1,
                                             .pins = {2}};
    TEST_ASSERT_EQUAL_INT(0, call());
    uint32_t ch = res.id;
    const uint8_t eleven[11] = {0x48, 0x6b, 0x10, 0x41, 0, 1, 2, 3, 4, 5, 6};
    const uint8_t twelve[12] = {0x48, 0x6b, 0x10, 0x41};
    queue(ch, J2534_VPW, J2534_WAIT_P3, eleven, sizeof(eleven));
    TEST_ASSERT_EQUAL_INT(J2534_MSG, call());
    queue(ch, J2534_VPW, 0, twelve, sizeof(twelve));
    TEST_ASSERT_EQUAL_INT(J2534_MSG, call());
    queue(ch, J2534_VPW, 0, eleven, sizeof(eleven));
    TEST_ASSERT_EQUAL_INT(0, call());
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(1, fake_bus_sent_count(FAKE_BUS_J1850_VPW));
}

TEST(kline_iso9141_queue_enforces_checksum_and_flag_limits) {
    uint32_t ch = hds_channel(true);
    const uint8_t pid00[] = {0x68, 0x6a, 0xf1, 1, 0, 0xc4};
    queue(ch, J2534_ISO9141, 0x100, pid00, sizeof(pid00));
    TEST_ASSERT_EQUAL_INT(J2534_MSG, call());
    uint8_t full[260] = {0x68, 0x6a, 0xf1, 1};
    queue(ch, J2534_ISO9141, 0, full, sizeof(full));
    TEST_ASSERT_EQUAL_INT(J2534_MSG, call());
    command(opendiag_Request_start_periodic_tag);
    opendiag_Periodic *p = &req.command.start_periodic;
    p->channel = ch;
    p->interval_ms = 10;
    p->has_message = true;
    p->message.protocol = J2534_ISO9141;
    p->message.data.size = 13;
    memset(p->message.data.bytes, 0x55, 13);
    TEST_ASSERT_EQUAL_INT(J2534_MSG, call());
    queue(ch, J2534_ISO9141, J2534_WAIT_P3, pid00, sizeof(pid00));
    TEST_ASSERT_EQUAL_INT(0, call());
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(1, fake_bus_sent_count(FAKE_BUS_KLINE));
}

TEST(kwp_queue_checks_format_length_and_address_bytes) {
    uint32_t ch = kwp_channel();
    const uint8_t reserved[] = {0x40, 0, 0, 0};
    queue(ch, J2534_ISO14230, 0, reserved, sizeof(reserved));
    TEST_ASSERT_EQUAL_INT(J2534_MSG, call());
    const uint8_t no_length[] = {0x00};
    queue(ch, J2534_ISO14230, 0, no_length, sizeof(no_length));
    TEST_ASSERT_EQUAL_INT(J2534_MSG, call());
    const uint8_t zero_body[] = {0x00, 0x00, 1, 2};
    queue(ch, J2534_ISO14230, 0, zero_body, sizeof(zero_body));
    TEST_ASSERT_EQUAL_INT(J2534_MSG, call());
    const uint8_t short_body[] = {0x00, 0x03, 1, 2};
    queue(ch, J2534_ISO14230, 0, short_body, sizeof(short_body));
    TEST_ASSERT_EQUAL_INT(J2534_MSG, call());
    const uint8_t addressed[] = {0x68, 0x6a, 0xf1, 1, 0, 0xc4};
    queue(ch, J2534_ISO14230, 0, addressed, sizeof(addressed));
    TEST_ASSERT_EQUAL_INT(J2534_MSG, call());
    const uint8_t ok[] = {0x00, 0x03, 1, 2, 3};
    queue(ch, J2534_ISO14230, 0, ok, sizeof(ok));
    TEST_ASSERT_EQUAL_INT(0, call());
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(1, fake_bus_sent_count(FAKE_BUS_KLINE));
}

TEST(fast_init_maps_each_driver_error_to_its_j2534_status) {
    uint32_t ch = hds_channel(false);
    const struct {
        int bus_rc;
        uint32_t status;
    } cases[] = {
        {BUS_ERR_NO_SPACE, J2534_FULL},
        {BUS_ERR_TOO_LONG, J2534_MSG},
        {BUS_ERR_BAD_ARG, J2534_MSG},
        {BUS_ERR_UNSUPPORTED, J2534_NOT_SUPPORTED},
        {BUS_ERR_NOT_READY, J2534_CHANNEL},
    };
    for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
        fake_bus_kline_connect_result(cases[i].bus_rc);
        hds_init(ch, 0, true);
        TEST_ASSERT_EQUAL_INT(cases[i].status, call());
        TEST_ASSERT_FALSE(res.has_message);
    }
    fake_bus_kline_connect_result(0);
    hds_init(ch, 0, true);
    TEST_ASSERT_EQUAL_INT(0, call());
}

TEST(loopback_reports_a_successful_can_transmit_as_tx_message) {
    uint32_t ch = connect_can(0);
    filter(ch, 1, 0, 0);
    const uint8_t frame_bytes[] = {0, 0, 7, 0xdf, 1, 2};
    queue(ch, J2534_CAN, 0, frame_bytes, sizeof(frame_bytes));
    TEST_ASSERT_EQUAL_INT(0, call());
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(0, read_message(ch));
    TEST_ASSERT_EQUAL_INT(J2534_TX_SUCCESS, res.message.rx_status);
    TEST_ASSERT_EQUAL_INT(J2534_EMPTY, read_message(ch));

    command(opendiag_Request_ioctl_tag);
    req.command.ioctl.target = ch;
    req.command.ioctl.id = 2;
    req.command.ioctl.config_count = 1;
    req.command.ioctl.config[0] =
        (opendiag_Config){.parameter = BUS_P_LOOPBACK, .value = 1};
    TEST_ASSERT_EQUAL_INT(0, call());
    command(opendiag_Request_ioctl_tag);
    req.command.ioctl.target = ch;
    req.command.ioctl.id = 1;
    req.command.ioctl.config_count = 1;
    req.command.ioctl.config[0] =
        (opendiag_Config){.parameter = BUS_P_LOOPBACK, .value = 0};
    TEST_ASSERT_EQUAL_INT(0, call());
    TEST_ASSERT_EQUAL_INT(1, res.config_count);
    TEST_ASSERT_EQUAL_INT(1, res.config[0].value);

    queue(ch, J2534_CAN, 0, frame_bytes, sizeof(frame_bytes));
    TEST_ASSERT_EQUAL_INT(0, call());
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(0, read_message(ch));
    TEST_ASSERT_EQUAL_INT(J2534_TX_MSG, res.message.rx_status);
    TEST_ASSERT_EQUAL_INT(0, res.message.handle);
    TEST_ASSERT_EQUAL_INT(sizeof(frame_bytes), res.message.data.size);
    TEST_ASSERT_EQUAL_MEM(frame_bytes, res.message.data.bytes,
                          sizeof(frame_bytes));
    TEST_ASSERT_EQUAL_INT(0, read_message(ch));
    TEST_ASSERT_EQUAL_INT(J2534_TX_SUCCESS, res.message.rx_status);
    TEST_ASSERT_EQUAL_INT(42, res.message.handle);
}

TEST(periodic_indications_carry_the_handle_for_success_and_failure) {
    uint32_t ch = connect_can(0);
    command(opendiag_Request_start_periodic_tag);
    opendiag_Periodic *p = &req.command.start_periodic;
    p->channel = ch;
    p->interval_ms = 10;
    p->has_message = true;
    p->message.protocol = J2534_CAN;
    p->message.handle = 77;
    p->message.data.size = 5;
    memcpy(p->message.data.bytes, "\0\0\x07\xdf\x55", 5);
    TEST_ASSERT_EQUAL_INT(0, call());
    uint32_t id = res.id;
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(1, fake_can_sent_count());
    TEST_ASSERT_EQUAL_INT(0, read_message(ch));
    TEST_ASSERT_EQUAL_INT(J2534_TX_SUCCESS, res.message.rx_status);
    TEST_ASSERT_EQUAL_INT(77, res.message.handle);
    TEST_ASSERT_EQUAL_INT(0, res.message.data.size);
    fake_can_fail_next_send();
    fake_clock_advance_ms(10);
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(0, read_message(ch));
    TEST_ASSERT_EQUAL_INT(J2534_TX_FAILED, res.message.rx_status);
    TEST_ASSERT_EQUAL_INT(77, res.message.handle);
    command(opendiag_Request_stop_periodic_tag);
    req.command.stop_periodic = (opendiag_Object){ch, id};
    TEST_ASSERT_EQUAL_INT(0, call());
}

TEST(half_duplex_logical_transmit_waits_for_an_inbound_segment) {
    uint32_t ch = logical_at(connect_can(0), 0xe8, 0xe0, false);
    const uint8_t first[] = {0x10, 10, 1, 2, 3, 4, 5, 6};
    const uint8_t last[] = {0x21, 7, 8, 9, 10, 0, 0, 0};
    const uint8_t msg[] = {0, 0, 7, 0xe0, 0x3e};
    fake_can_stage_stale(0x7e8, 8, first);
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(1, fake_can_sent_count());
    TEST_ASSERT_EQUAL_INT(0, read_message(ch));
    TEST_ASSERT_EQUAL_INT(J2534_START, res.message.rx_status);
    queue(ch, J2534_ISOTP, J2534_PAD, msg, sizeof(msg));
    TEST_ASSERT_EQUAL_INT(0, call());
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(1, fake_can_sent_count());
    fake_can_stage_stale(0x7e8, 8, last);
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(0, read_message(ch));
    TEST_ASSERT_EQUAL_INT(14, res.message.data.size);
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(2, fake_can_sent_count());
    TEST_ASSERT_EQUAL_INT(0x01, fake_can_sent(1)->data[0]);
    TEST_ASSERT_EQUAL_INT(0x3e, fake_can_sent(1)->data[1]);
}

TEST(flow_control_overflow_fails_the_logical_transmit) {
    uint32_t ch = logical_at(connect_can(0), 0xe8, 0xe0, false);
    uint8_t data[14] = {0, 0, 7, 0xe0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10};
    queue(ch, J2534_ISOTP, J2534_PAD, data, sizeof(data));
    TEST_ASSERT_EQUAL_INT(0, call());
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(1, fake_can_sent_count());
    TEST_ASSERT_EQUAL_INT(0x10, fake_can_sent(0)->data[0]);
    const uint8_t overflow[] = {0x32, 0, 0, 0, 0, 0, 0, 0};
    fake_can_stage_stale(0x7e8, 8, overflow);
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(0, read_message(ch));
    TEST_ASSERT_EQUAL_INT(J2534_TX_FAILED, res.message.rx_status);
    TEST_ASSERT_EQUAL_INT(42, res.message.handle);
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(1, fake_can_sent_count());
}

static bool legacy_scenario(bool legacy) {
    uint32_t physical = connect_can(0);
    uint32_t a = logical_at(physical, 0xe8, 0xe0, legacy);
    uint32_t b = logical_at(physical, 0xe9, 0xe1, legacy);
    j2534_repeat_setup_t setup = repeat_setup(J2534_ISOTP, 0);
    const uint8_t target[] = {0, 0, 7, 0xe1, 0x3e};
    setup.message.flags = 0;
    setup.message.len = sizeof(target);
    memcpy(setup.message.data, target, sizeof(target));
    setup.mask.data[0] = 0;
    setup.pattern.data[0] = 0;
    uint32_t id = start_repeat(b, &setup);
    j2534_core_poll();
    fake_clock_advance_ms(1);
    const uint8_t first[] = {0x10, 10, 1, 2, 3, 4, 5, 6};
    const uint8_t last[] = {0x21, 7, 8, 9, 10, 0, 0, 0};
    fake_can_stage_stale(0x7e8, 8, first);
    j2534_core_poll();
    TEST_ASSERT_TRUE(repeat_active(b, id));
    fake_can_stage_stale(0x7e8, 8, last);
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(0, read_message(a));
    TEST_ASSERT_EQUAL_INT(J2534_START, res.message.rx_status);
    TEST_ASSERT_EQUAL_INT(0, read_message(a));
    TEST_ASSERT_EQUAL_INT(14, res.message.data.size);
    bool active = repeat_active(b, id);
    command(opendiag_Request_disconnect_tag);
    req.command.disconnect.id = physical;
    TEST_ASSERT_EQUAL_INT(0, call());
    return active;
}

TEST(legacy_peer_completes_repeat_jobs_for_segments_it_did_not_receive) {
    TEST_ASSERT_FALSE(legacy_scenario(true));
    TEST_ASSERT_TRUE(legacy_scenario(false));
}

/* configure_logical(), configure_channel() and ioctl_request() in j2534.c.
 * The numbers below are the wire values of the private enums in j2534.c. */
enum {
    TST_IOCTL_GET_CONFIG = 1,
    TST_IOCTL_SET_CONFIG = 2,
    TST_IOCTL_CLEAR_FILTERS = 10,
    TST_CFG_BLOCK_SIZE = 0x1e,
    TST_CFG_STMIN = 0x1f,
    TST_CFG_WAIT_LIMIT = 0x25,
    TST_CFG_PAD_VALUE = 0x2b,
    TST_CFG_N_AS = 0x2c,
    TST_CFG_N_AR = 0x2d,
    TST_CFG_N_BS = 0x2e,
    TST_CFG_N_CR = 0x2f,
};

static uint32_t ioctl_call(uint32_t target, uint32_t id) {
    command(opendiag_Request_ioctl_tag);
    req.command.ioctl.target = target;
    req.command.ioctl.id = id;
    return call();
}

static uint32_t ioctl_with_data(uint32_t target, uint32_t id,
                                const uint8_t *data, size_t len) {
    command(opendiag_Request_ioctl_tag);
    req.command.ioctl.target = target;
    req.command.ioctl.id = id;
    req.command.ioctl.data.size = (pb_size_t)len;
    memcpy(req.command.ioctl.data.bytes, data, len);
    return call();
}

static uint32_t config_call(uint32_t target, bool set, uint32_t param,
                            uint32_t value) {
    command(opendiag_Request_ioctl_tag);
    req.command.ioctl.target = target;
    req.command.ioctl.id = set ? TST_IOCTL_SET_CONFIG : TST_IOCTL_GET_CONFIG;
    req.command.ioctl.config_count = 1;
    req.command.ioctl.config[0] =
        (opendiag_Config){.parameter = param, .value = value};
    return call();
}

static uint32_t config_get(uint32_t target, uint32_t param) {
    TEST_ASSERT_EQUAL_INT(0, config_call(target, false, param, 0));
    TEST_ASSERT_EQUAL_INT(1, res.config_count);
    TEST_ASSERT_EQUAL_INT(param, res.config[0].parameter);
    return res.config[0].value;
}

static void config_set(uint32_t target, uint32_t param, uint32_t value) {
    TEST_ASSERT_EQUAL_INT(0, config_call(target, true, param, value));
}

static uint32_t kline_channel(uint32_t protocol, uint32_t flags) {
    command(opendiag_Request_connect_tag);
    req.command.connect = (opendiag_Connect){.device = dev,
                                             .protocol = protocol,
                                             .flags = flags,
                                             .baudrate = 10400,
                                             .connector = 1,
                                             .pins_count = 2,
                                             .pins = {7, 15}};
    TEST_ASSERT_EQUAL_INT(0, call());
    return res.id;
}

static void disconnect_channel(uint32_t channel) {
    command(opendiag_Request_disconnect_tag);
    req.command.disconnect.id = channel;
    TEST_ASSERT_EQUAL_INT(0, call());
}

TEST(logical_config_reports_defaults_and_rejects_unknown_parameters) {
    uint32_t ch = logical_at(connect_can(0), 0xe8, 0xe0, false);
    TEST_ASSERT_EQUAL_INT(0, config_get(ch, TST_CFG_BLOCK_SIZE));
    TEST_ASSERT_EQUAL_INT(0, config_get(ch, TST_CFG_STMIN));
    TEST_ASSERT_EQUAL_INT(255, config_get(ch, TST_CFG_WAIT_LIMIT));
    TEST_ASSERT_EQUAL_INT(0, config_get(ch, TST_CFG_PAD_VALUE));
    TEST_ASSERT_EQUAL_INT(1000, config_get(ch, TST_CFG_N_AS));
    TEST_ASSERT_EQUAL_INT(1000, config_get(ch, TST_CFG_N_AR));
    TEST_ASSERT_EQUAL_INT(1000, config_get(ch, TST_CFG_N_BS));
    TEST_ASSERT_EQUAL_INT(1000, config_get(ch, TST_CFG_N_CR));
    TEST_ASSERT_EQUAL_INT(J2534_PARAM, config_call(ch, false, 0x30, 0));
    TEST_ASSERT_EQUAL_INT(J2534_PARAM, config_call(ch, true, 0x30, 1));
    TEST_ASSERT_EQUAL_INT(J2534_PARAM,
                          config_call(ch, false, BUS_P_DATA_RATE, 0));
    TEST_ASSERT_EQUAL_INT(J2534_PARAM,
                          config_call(ch, true, BUS_P_DATA_RATE, 500000));
}

TEST(logical_config_set_round_trips_each_parameter_and_enforces_ranges) {
    uint32_t ch = logical_at(connect_can(0), 0xe8, 0xe0, false);

    config_set(ch, TST_CFG_BLOCK_SIZE, 3);
    TEST_ASSERT_EQUAL_INT(3, config_get(ch, TST_CFG_BLOCK_SIZE));
    config_set(ch, TST_CFG_BLOCK_SIZE, 255);
    TEST_ASSERT_EQUAL_INT(255, config_get(ch, TST_CFG_BLOCK_SIZE));
    TEST_ASSERT_EQUAL_INT(J2534_VALUE,
                          config_call(ch, true, TST_CFG_BLOCK_SIZE, 256));
    TEST_ASSERT_EQUAL_INT(255, config_get(ch, TST_CFG_BLOCK_SIZE));

    config_set(ch, TST_CFG_STMIN, 0x7f);
    TEST_ASSERT_EQUAL_INT(0x7f, config_get(ch, TST_CFG_STMIN));
    config_set(ch, TST_CFG_STMIN, 0xf1);
    TEST_ASSERT_EQUAL_INT(0xf1, config_get(ch, TST_CFG_STMIN));
    config_set(ch, TST_CFG_STMIN, 0xf9);
    TEST_ASSERT_EQUAL_INT(0xf9, config_get(ch, TST_CFG_STMIN));
    TEST_ASSERT_EQUAL_INT(J2534_VALUE,
                          config_call(ch, true, TST_CFG_STMIN, 0x80));
    TEST_ASSERT_EQUAL_INT(J2534_VALUE,
                          config_call(ch, true, TST_CFG_STMIN, 0xf0));
    TEST_ASSERT_EQUAL_INT(J2534_VALUE,
                          config_call(ch, true, TST_CFG_STMIN, 0xfa));
    TEST_ASSERT_EQUAL_INT(J2534_VALUE,
                          config_call(ch, true, TST_CFG_STMIN, 0x100));
    TEST_ASSERT_EQUAL_INT(0xf9, config_get(ch, TST_CFG_STMIN));

    config_set(ch, TST_CFG_WAIT_LIMIT, 7);
    TEST_ASSERT_EQUAL_INT(7, config_get(ch, TST_CFG_WAIT_LIMIT));
    TEST_ASSERT_EQUAL_INT(J2534_VALUE,
                          config_call(ch, true, TST_CFG_WAIT_LIMIT, 256));
    TEST_ASSERT_EQUAL_INT(7, config_get(ch, TST_CFG_WAIT_LIMIT));

    config_set(ch, TST_CFG_PAD_VALUE, 0xaa);
    TEST_ASSERT_EQUAL_INT(0xaa, config_get(ch, TST_CFG_PAD_VALUE));
    config_set(ch, TST_CFG_PAD_VALUE, 255);
    TEST_ASSERT_EQUAL_INT(255, config_get(ch, TST_CFG_PAD_VALUE));
    TEST_ASSERT_EQUAL_INT(J2534_VALUE,
                          config_call(ch, true, TST_CFG_PAD_VALUE, 256));
    TEST_ASSERT_EQUAL_INT(255, config_get(ch, TST_CFG_PAD_VALUE));

    config_set(ch, TST_CFG_N_AS, 25);
    TEST_ASSERT_EQUAL_INT(25, config_get(ch, TST_CFG_N_AS));
    TEST_ASSERT_EQUAL_INT(J2534_VALUE, config_call(ch, true, TST_CFG_N_AS, 0));
    TEST_ASSERT_EQUAL_INT(J2534_VALUE,
                          config_call(ch, true, TST_CFG_N_AS, 60001));
    config_set(ch, TST_CFG_N_AS, 60000);
    TEST_ASSERT_EQUAL_INT(60000, config_get(ch, TST_CFG_N_AS));

    config_set(ch, TST_CFG_N_AR, 30);
    TEST_ASSERT_EQUAL_INT(30, config_get(ch, TST_CFG_N_AR));
    config_set(ch, TST_CFG_N_BS, 40);
    TEST_ASSERT_EQUAL_INT(40, config_get(ch, TST_CFG_N_BS));
    TEST_ASSERT_EQUAL_INT(J2534_VALUE, config_call(ch, true, TST_CFG_N_BS, 0));
    TEST_ASSERT_EQUAL_INT(40, config_get(ch, TST_CFG_N_BS));
    config_set(ch, TST_CFG_N_CR, 50);
    TEST_ASSERT_EQUAL_INT(50, config_get(ch, TST_CFG_N_CR));
    TEST_ASSERT_EQUAL_INT(30, config_get(ch, TST_CFG_N_AR));
}

TEST(logical_config_is_refused_while_a_request_is_queued_or_in_flight) {
    uint32_t ch = logical_at(connect_can(0), 0xe8, 0xe0, false);
    const uint8_t request[] = {0, 0, 7, 0xe0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10};
    queue(ch, J2534_ISOTP, J2534_PAD, request, sizeof(request));
    TEST_ASSERT_EQUAL_INT(0, call());
    TEST_ASSERT_EQUAL_INT(J2534_CONFLICT,
                          config_call(ch, true, TST_CFG_BLOCK_SIZE, 4));
    TEST_ASSERT_EQUAL_INT(0, config_get(ch, TST_CFG_BLOCK_SIZE));
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(1, fake_can_sent_count());
    TEST_ASSERT_EQUAL_INT(J2534_CONFLICT,
                          config_call(ch, true, TST_CFG_BLOCK_SIZE, 4));
    const uint8_t fc[] = {0x30, 0, 0};
    fake_can_stage_stale(0x7e8, 3, fc);
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(2, fake_can_sent_count());
    TEST_ASSERT_EQUAL_INT(0, read_message(ch));
    TEST_ASSERT_EQUAL_INT(J2534_TX_SUCCESS, res.message.rx_status);
    config_set(ch, TST_CFG_BLOCK_SIZE, 4);
    TEST_ASSERT_EQUAL_INT(4, config_get(ch, TST_CFG_BLOCK_SIZE));
}

TEST(logical_config_is_refused_while_a_segmented_reception_is_open) {
    uint32_t ch = logical_at(connect_can(0), 0xe8, 0xe0, false);
    const uint8_t first[] = {0x10, 10, 1, 2, 3, 4, 5, 6};
    const uint8_t last[] = {0x21, 7, 8, 9, 10, 0, 0, 0};
    fake_can_stage_stale(0x7e8, 8, first);
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(1, fake_can_sent_count());
    TEST_ASSERT_EQUAL_INT(0, read_message(ch));
    TEST_ASSERT_EQUAL_INT(J2534_START, res.message.rx_status);
    TEST_ASSERT_EQUAL_INT(J2534_CONFLICT,
                          config_call(ch, true, TST_CFG_STMIN, 5));
    TEST_ASSERT_EQUAL_INT(0, config_get(ch, TST_CFG_STMIN));
    fake_can_stage_stale(0x7e8, 8, last);
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(0, read_message(ch));
    TEST_ASSERT_EQUAL_INT(14, res.message.data.size);
    config_set(ch, TST_CFG_STMIN, 5);
    TEST_ASSERT_EQUAL_INT(5, config_get(ch, TST_CFG_STMIN));
}

TEST(flow_control_frame_carries_the_configured_block_size_and_stmin) {
    uint32_t ch = logical_at(connect_can(0), 0xe8, 0xe0, false);
    config_set(ch, TST_CFG_BLOCK_SIZE, 2);
    config_set(ch, TST_CFG_STMIN, 5);
    const uint8_t first[] = {0x10, 10, 1, 2, 3, 4, 5, 6};
    fake_can_stage_stale(0x7e8, 8, first);
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(1, fake_can_sent_count());
    TEST_ASSERT_EQUAL_INT(0x30, fake_can_sent(0)->data[0]);
    TEST_ASSERT_EQUAL_INT(2, fake_can_sent(0)->data[1]);
    TEST_ASSERT_EQUAL_INT(5, fake_can_sent(0)->data[2]);
}

TEST(single_frame_padding_uses_the_configured_pad_value) {
    uint32_t ch = logical_at(connect_can(0), 0xe8, 0xe0, false);
    config_set(ch, TST_CFG_PAD_VALUE, 0xaa);
    const uint8_t sf[] = {0, 0, 7, 0xe0, 1, 2, 3};
    queue(ch, J2534_ISOTP, J2534_PAD, sf, sizeof(sf));
    TEST_ASSERT_EQUAL_INT(0, call());
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(1, fake_can_sent_count());
    const struct can_frame *frame = fake_can_sent(0);
    TEST_ASSERT_EQUAL_INT(0x03, frame->data[0]);
    TEST_ASSERT_EQUAL_MEM("\x01\x02\x03", frame->data + 1, 3);
    for (unsigned i = 4; i < 8; i++)
        TEST_ASSERT_EQUAL_INT(0xaa, frame->data[i]);
}

TEST(config_ioctl_validates_stray_arguments_and_reports_every_entry) {
    uint32_t ch = logical_at(connect_can(0), 0xe8, 0xe0, false);
    const uint8_t one[] = {1};
    TEST_ASSERT_EQUAL_INT(J2534_VALUE,
                          ioctl_with_data(ch, TST_IOCTL_GET_CONFIG, one, 1));
    TEST_ASSERT_EQUAL_INT(J2534_VALUE,
                          ioctl_with_data(ch, TST_IOCTL_SET_CONFIG, one, 1));
    command(opendiag_Request_ioctl_tag);
    req.command.ioctl.target = ch;
    req.command.ioctl.id = TST_IOCTL_GET_CONFIG;
    req.command.ioctl.connector = 1;
    TEST_ASSERT_EQUAL_INT(J2534_VALUE, call());
    command(opendiag_Request_ioctl_tag);
    req.command.ioctl.target = ch;
    req.command.ioctl.id = TST_IOCTL_SET_CONFIG;
    req.command.ioctl.pin = 1;
    TEST_ASSERT_EQUAL_INT(J2534_VALUE, call());

    command(opendiag_Request_ioctl_tag);
    req.command.ioctl.target = ch;
    req.command.ioctl.id = TST_IOCTL_GET_CONFIG;
    TEST_ASSERT_EQUAL_INT(0, call());
    TEST_ASSERT_EQUAL_INT(0, res.config_count);

    config_set(ch, TST_CFG_STMIN, 6);
    command(opendiag_Request_ioctl_tag);
    req.command.ioctl.target = ch;
    req.command.ioctl.id = TST_IOCTL_GET_CONFIG;
    req.command.ioctl.config_count = 2;
    req.command.ioctl.config[0] =
        (opendiag_Config){.parameter = TST_CFG_BLOCK_SIZE};
    req.command.ioctl.config[1] = (opendiag_Config){.parameter = TST_CFG_STMIN};
    TEST_ASSERT_EQUAL_INT(0, call());
    TEST_ASSERT_EQUAL_INT(2, res.config_count);
    TEST_ASSERT_EQUAL_INT(TST_CFG_BLOCK_SIZE, res.config[0].parameter);
    TEST_ASSERT_EQUAL_INT(0, res.config[0].value);
    TEST_ASSERT_EQUAL_INT(TST_CFG_STMIN, res.config[1].parameter);
    TEST_ASSERT_EQUAL_INT(6, res.config[1].value);

    command(opendiag_Request_ioctl_tag);
    req.command.ioctl.target = ch;
    req.command.ioctl.id = TST_IOCTL_SET_CONFIG;
    req.command.ioctl.config_count = 2;
    req.command.ioctl.config[0] =
        (opendiag_Config){.parameter = TST_CFG_BLOCK_SIZE, .value = 4};
    req.command.ioctl.config[1] =
        (opendiag_Config){.parameter = TST_CFG_STMIN, .value = 0x80};
    TEST_ASSERT_EQUAL_INT(J2534_VALUE, call());
    TEST_ASSERT_EQUAL_INT(6, config_get(ch, TST_CFG_STMIN));
}

TEST(non_config_ioctl_rejects_stray_config_connector_pin_and_data) {
    uint32_t ch = connect_can(0);
    command(opendiag_Request_ioctl_tag);
    req.command.ioctl.target = ch;
    req.command.ioctl.id = BUS_IOCTL_CLEAR_TX_QUEUE;
    req.command.ioctl.config_count = 1;
    req.command.ioctl.config[0] =
        (opendiag_Config){.parameter = TST_CFG_BLOCK_SIZE, .value = 1};
    TEST_ASSERT_EQUAL_INT(J2534_VALUE, call());
    command(opendiag_Request_ioctl_tag);
    req.command.ioctl.target = ch;
    req.command.ioctl.id = BUS_IOCTL_CLEAR_TX_QUEUE;
    req.command.ioctl.connector = 1;
    TEST_ASSERT_EQUAL_INT(J2534_VALUE, call());
    command(opendiag_Request_ioctl_tag);
    req.command.ioctl.target = ch;
    req.command.ioctl.id = BUS_IOCTL_CLEAR_TX_QUEUE;
    req.command.ioctl.pin = 1;
    TEST_ASSERT_EQUAL_INT(J2534_VALUE, call());
    const uint8_t one[] = {1};
    TEST_ASSERT_EQUAL_INT(J2534_MSG,
                          ioctl_with_data(ch, BUS_IOCTL_CLEAR_TX_QUEUE, one, 1));
    TEST_ASSERT_EQUAL_INT(J2534_OK, ioctl_call(ch, BUS_IOCTL_CLEAR_TX_QUEUE));
}

TEST(physical_config_exposes_only_the_bus_parameters) {
    uint32_t ch = connect_can(0);
    TEST_ASSERT_EQUAL_INT(J2534_PARAM, config_call(ch, false, TST_CFG_BLOCK_SIZE,
                                                   0));
    TEST_ASSERT_EQUAL_INT(J2534_PARAM, config_call(ch, true, TST_CFG_BLOCK_SIZE,
                                                   4));
    TEST_ASSERT_EQUAL_INT(J2534_PARAM,
                          config_call(ch, false, BUS_P_CHECKSUM_RX, 0));
    TEST_ASSERT_EQUAL_INT(J2534_PARAM, config_call(ch, false, BUS_P_P1_MAX, 0));
    TEST_ASSERT_EQUAL_INT(500000, config_get(ch, BUS_P_DATA_RATE));
    TEST_ASSERT_EQUAL_INT(J2534_OK,
                          config_call(ch, true, BUS_P_DATA_RATE, 500000));
    TEST_ASSERT_EQUAL_INT(J2534_VALUE,
                          config_call(ch, true, BUS_P_DATA_RATE, 400000));
    TEST_ASSERT_EQUAL_INT(500000, config_get(ch, BUS_P_DATA_RATE));
    TEST_ASSERT_EQUAL_INT(J2534_OK,
                          config_call(ch, true, BUS_P_DATA_RATE, 250000));
    TEST_ASSERT_EQUAL_INT(250000, config_get(ch, BUS_P_DATA_RATE));

    TEST_ASSERT_EQUAL_INT(J2534_VALUE,
                          config_call(ch, true, BUS_P_LOOPBACK, 2));
    TEST_ASSERT_EQUAL_INT(0, config_get(ch, BUS_P_LOOPBACK));
    config_set(ch, BUS_P_LOOPBACK, 1);
    TEST_ASSERT_EQUAL_INT(1, config_get(ch, BUS_P_LOOPBACK));
}

TEST(kline_parameters_reach_the_driver_and_a_busy_bus_refuses_them) {
    uint32_t ch = kline_channel(J2534_ISO9141, J2534_CHECKSUM_DISABLED);
    config_set(ch, BUS_P_DATA_RATE, 9600);
    TEST_ASSERT_EQUAL_INT(9600, config_get(ch, BUS_P_DATA_RATE));
    TEST_ASSERT_EQUAL_INT(J2534_PARAM, config_call(ch, false, BUS_P_P1_MAX, 0));
    TEST_ASSERT_EQUAL_INT(J2534_VALUE, config_call(ch, true, BUS_P_LOOPBACK, 2));

    const uint8_t pid00[] = {0x68, 0x6a, 0xf1, 1, 0, 0xc4};
    queue(ch, J2534_ISO9141, J2534_WAIT_P3, pid00, sizeof(pid00));
    TEST_ASSERT_EQUAL_INT(0, call());
    fake_bus_tx_hold(true);
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(J2534_VALUE,
                          config_call(ch, true, BUS_P_LOOPBACK, 1));
    TEST_ASSERT_EQUAL_INT(0, config_get(ch, BUS_P_LOOPBACK));
    fake_bus_tx_hold(false);
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(1, fake_bus_sent_count(FAKE_BUS_KLINE));
    config_set(ch, BUS_P_LOOPBACK, 1);
    TEST_ASSERT_EQUAL_INT(1, config_get(ch, BUS_P_LOOPBACK));
}

TEST(five_baud_ioctl_is_kline_only_and_checks_its_argument) {
    uint32_t can = connect_can(0);
    TEST_ASSERT_EQUAL_INT(J2534_IOCTL,
                          ioctl_call(can, BUS_IOCTL_FIVE_BAUD_INIT));
    TEST_ASSERT_EQUAL_INT(J2534_IOCTL, ioctl_call(can, BUS_IOCTL_FAST_INIT));
    disconnect_channel(can);

    uint32_t ch = kline_channel(J2534_ISO9141, J2534_CHECKSUM_DISABLED);
    const uint8_t two[] = {0x33, 0x44};
    const uint8_t one[] = {0x33};
    TEST_ASSERT_EQUAL_INT(J2534_MSG,
                          ioctl_with_data(ch, BUS_IOCTL_FIVE_BAUD_INIT, two, 2));
    TEST_ASSERT_EQUAL_INT(J2534_MSG, ioctl_call(ch, BUS_IOCTL_FIVE_BAUD_INIT));
    TEST_ASSERT_EQUAL_INT(J2534_IOCTL,
                          ioctl_with_data(ch, BUS_IOCTL_FAST_INIT, two, 2));

    const uint8_t pid00[] = {0x68, 0x6a, 0xf1, 1, 0, 0xc4};
    queue(ch, J2534_ISO9141, J2534_WAIT_P3, pid00, sizeof(pid00));
    TEST_ASSERT_EQUAL_INT(0, call());
    TEST_ASSERT_EQUAL_INT(J2534_CONFLICT,
                          ioctl_with_data(ch, BUS_IOCTL_FIVE_BAUD_INIT, one, 1));
}

TEST(five_baud_ioctl_passes_the_address_and_returns_the_key_bytes) {
    uint32_t ch = kline_channel(J2534_ISO9141, J2534_CHECKSUM_DISABLED);
    const uint8_t addr[] = {0x33};
    TEST_ASSERT_EQUAL_INT(J2534_OK,
                          ioctl_with_data(ch, BUS_IOCTL_FIVE_BAUD_INIT, addr, 1));
    TEST_ASSERT_EQUAL_INT(2, res.data.size);
    TEST_ASSERT_EQUAL_MEM("\x08\x08", res.data.bytes, 2);
    TEST_ASSERT_EQUAL_INT(0x33, fake_bus_kline_last_init()->address);
    TEST_ASSERT_EQUAL_INT(1, fake_bus_sync_count());
}

TEST(fast_init_ioctl_is_iso14230_only_and_checks_its_request) {
    uint32_t iso = kline_channel(J2534_ISO9141, J2534_CHECKSUM_DISABLED);
    const uint8_t msg[] = {0x00, 0x03, 1, 2, 3};
    TEST_ASSERT_EQUAL_INT(J2534_IOCTL,
                          ioctl_with_data(iso, BUS_IOCTL_FAST_INIT, msg, 5));
    disconnect_channel(iso);

    uint32_t kwp = kline_channel(J2534_ISO14230, 0);
    const uint8_t none[1] = {0};
    TEST_ASSERT_EQUAL_INT(J2534_MSG,
                          ioctl_with_data(kwp, BUS_IOCTL_FAST_INIT, none, 0));
    const uint8_t nine[9] = {0x00, 0x03, 1, 2, 3, 0, 0, 0, 0};
    TEST_ASSERT_EQUAL_INT(J2534_MSG,
                          ioctl_with_data(kwp, BUS_IOCTL_FAST_INIT, nine, 9));
    const uint8_t reserved[] = {0x40, 0, 0, 0};
    TEST_ASSERT_EQUAL_INT(
        J2534_MSG, ioctl_with_data(kwp, BUS_IOCTL_FAST_INIT, reserved, 4));
    TEST_ASSERT_EQUAL_INT(0, fake_bus_sync_count());
}

TEST(fast_init_ioctl_refuses_checksum_disabled_channels) {
    uint32_t kwp = kline_channel(J2534_ISO14230, J2534_CHECKSUM_DISABLED);
    const uint8_t msg[] = {0x00, 0x03, 1, 2, 3};
    TEST_ASSERT_EQUAL_INT(J2534_NOT_SUPPORTED,
                          ioctl_with_data(kwp, BUS_IOCTL_FAST_INIT, msg, 5));
    TEST_ASSERT_EQUAL_INT(0, fake_bus_sync_count());
}

TEST(fast_init_ioctl_passes_the_request_and_returns_the_reply_without_its_last_byte) {
    uint32_t kwp = kline_channel(J2534_ISO14230, 0);
    const uint8_t msg[] = {0x00, 0x03, 1, 2, 3};
    TEST_ASSERT_EQUAL_INT(J2534_OK,
                          ioctl_with_data(kwp, BUS_IOCTL_FAST_INIT, msg, 5));
    TEST_ASSERT_EQUAL_INT(0, res.data.size);
    TEST_ASSERT_EQUAL_INT(5, fake_bus_kline_last_init()->msg_len);
    TEST_ASSERT_EQUAL_MEM(msg, fake_bus_kline_last_init()->msg, 5);

    const uint8_t reply[] = {0xc1, 0xe9, 0x8f, 0x5c};
    fake_bus_kline_init_reply(reply, sizeof(reply), 99);
    TEST_ASSERT_EQUAL_INT(J2534_OK,
                          ioctl_with_data(kwp, BUS_IOCTL_FAST_INIT, msg, 5));
    TEST_ASSERT_EQUAL_INT(3, res.data.size);
    TEST_ASSERT_EQUAL_MEM("\xc1\xe9\x8f", res.data.bytes, 3);
    TEST_ASSERT_EQUAL_INT(2, fake_bus_sync_count());
}

TEST(five_baud_and_fast_init_report_a_failed_handshake_as_init) {
    uint32_t iso = kline_channel(J2534_ISO9141, J2534_CHECKSUM_DISABLED);
    const uint8_t addr[] = {0x33};
    fake_bus_kline_connect_result(BUS_ERR_INIT);
    TEST_ASSERT_EQUAL_INT(J2534_INIT,
                          ioctl_with_data(iso, BUS_IOCTL_FIVE_BAUD_INIT, addr, 1));
    disconnect_channel(iso);

    uint32_t kwp = kline_channel(J2534_ISO14230, 0);
    const uint8_t msg[] = {0x00, 0x03, 1, 2, 3};
    TEST_ASSERT_EQUAL_INT(J2534_INIT,
                          ioctl_with_data(kwp, BUS_IOCTL_FAST_INIT, msg, 5));
    fake_bus_kline_connect_result(0);
    TEST_ASSERT_EQUAL_INT(J2534_OK,
                          ioctl_with_data(kwp, BUS_IOCTL_FAST_INIT, msg, 5));
}

TEST(functional_address_ioctls_are_pwm_only_and_report_unsupported_drivers) {
    uint32_t kline = kline_channel(J2534_ISO9141, J2534_CHECKSUM_DISABLED);
    const uint8_t addr[] = {0x6a};
    TEST_ASSERT_EQUAL_INT(J2534_IOCTL,
                          ioctl_with_data(kline, BUS_IOCTL_ADD_FUNCT_ADDR,
                                          addr, 1));
    TEST_ASSERT_EQUAL_INT(J2534_IOCTL,
                          ioctl_with_data(kline, BUS_IOCTL_DEL_FUNCT_ADDR,
                                          addr, 1));
    disconnect_channel(kline);

    command(opendiag_Request_connect_tag);
    req.command.connect = (opendiag_Connect){.device = dev,
                                             .protocol = J2534_PWM,
                                             .baudrate = 41600,
                                             .connector = 1,
                                             .pins_count = 2,
                                             .pins = {2, 10}};
    TEST_ASSERT_EQUAL_INT(0, call());
    uint32_t pwm = res.id;
    TEST_ASSERT_EQUAL_INT(J2534_OK,
                          ioctl_with_data(pwm, BUS_IOCTL_ADD_FUNCT_ADDR, addr,
                                          0));
    TEST_ASSERT_EQUAL_INT(J2534_OK,
                          ioctl_with_data(pwm, BUS_IOCTL_DEL_FUNCT_ADDR, addr,
                                          0));
    TEST_ASSERT_EQUAL_INT(J2534_NOT_SUPPORTED,
                          ioctl_with_data(pwm, BUS_IOCTL_ADD_FUNCT_ADDR, addr,
                                          1));
    TEST_ASSERT_EQUAL_INT(J2534_NOT_SUPPORTED,
                          ioctl_with_data(pwm, BUS_IOCTL_DEL_FUNCT_ADDR, addr,
                                          1));
    TEST_ASSERT_EQUAL_INT(J2534_NOT_SUPPORTED,
                          ioctl_call(pwm, BUS_IOCTL_CLEAR_FUNCT_TABLE));
}

TEST(bus_on_is_can_only_and_clear_funct_table_is_pwm_only) {
    uint32_t kline = kline_channel(J2534_ISO9141, J2534_CHECKSUM_DISABLED);
    TEST_ASSERT_EQUAL_INT(J2534_IOCTL, ioctl_call(kline, BUS_IOCTL_BUS_ON));
    TEST_ASSERT_EQUAL_INT(J2534_IOCTL,
                          ioctl_call(kline, BUS_IOCTL_CLEAR_FUNCT_TABLE));
    TEST_ASSERT_EQUAL_INT(J2534_IOCTL, ioctl_call(kline, 0x7e));
    disconnect_channel(kline);

    uint32_t can = connect_can(0);
    /* The CAN fake has no ioctl table, so the driver reports BUS_ON as
     * unsupported and the firmware maps that failure to J2534_INIT. */
    TEST_ASSERT_EQUAL_INT(J2534_INIT, ioctl_call(can, BUS_IOCTL_BUS_ON));
    TEST_ASSERT_EQUAL_INT(J2534_IOCTL, ioctl_call(can, 0x7e));
    TEST_ASSERT_EQUAL_INT(J2534_IOCTL,
                          ioctl_call(can, BUS_IOCTL_CLEAR_FUNCT_TABLE));
}

TEST(clear_filters_restores_the_default_block_on_a_physical_channel) {
    uint32_t ch = connect_can(0);
    uint32_t lc = logical_at(ch, 0xe8, 0xe0, false);
    TEST_ASSERT_EQUAL_INT(J2534_IOCTL, ioctl_call(lc, TST_IOCTL_CLEAR_FILTERS));
    const uint8_t data[] = {1, 2, 3};
    filter(ch, 1, 0, 0);
    fake_can_stage_stale(0x7e8, 3, data);
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(0, read_message(ch));
    TEST_ASSERT_EQUAL_INT(J2534_OK, ioctl_call(ch, TST_IOCTL_CLEAR_FILTERS));
    fake_can_stage_stale(0x7e8, 3, data);
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(J2534_EMPTY, read_message(ch));
}

TEST(clear_periodic_removes_every_job_and_cancels_a_held_scheduled_frame) {
    uint32_t ch = connect_can(0);
    command(opendiag_Request_start_periodic_tag);
    opendiag_Periodic *p = &req.command.start_periodic;
    p->channel = ch;
    p->interval_ms = 10;
    p->has_message = true;
    p->message.protocol = J2534_CAN;
    p->message.data.size = 5;
    memcpy(p->message.data.bytes, "\0\0\x07\xdf\x55", 5);
    TEST_ASSERT_EQUAL_INT(0, call());
    uint32_t id = res.id;
    fake_bus_tx_hold(true);
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(J2534_OK, ioctl_call(ch, BUS_IOCTL_CLEAR_PERIODIC));
    fake_bus_tx_hold(false);
    j2534_core_poll();
    fake_clock_advance_ms(10);
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(0, fake_can_sent_count());
    command(opendiag_Request_stop_periodic_tag);
    req.command.stop_periodic = (opendiag_Object){ch, id};
    TEST_ASSERT_EQUAL_INT(J2534_MSG_ID, call());
}

TEST(clear_rx_on_a_physical_channel_drains_every_pending_frame) {
    uint32_t ch = connect_can(0);
    filter(ch, 1, 0, 0);
    const uint8_t data[8] = {0};
    for (unsigned i = 0; i < 40; i++)
        fake_can_stage_stale(0x100, 8, data);
    TEST_ASSERT_EQUAL_INT(J2534_OK, ioctl_call(ch, BUS_IOCTL_CLEAR_RX_QUEUE));
    TEST_ASSERT_EQUAL_INT(J2534_EMPTY, read_message(ch));
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(J2534_EMPTY, read_message(ch));
}

TEST(clear_rx_on_a_logical_channel_abandons_its_open_reception) {
    uint32_t ch = logical_at(connect_can(0), 0xe8, 0xe0, false);
    const uint8_t first[] = {0x10, 10, 1, 2, 3, 4, 5, 6};
    const uint8_t last[] = {0x21, 7, 8, 9, 10, 0, 0, 0};
    fake_can_stage_stale(0x7e8, 8, first);
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(1, fake_can_sent_count());
    TEST_ASSERT_EQUAL_INT(J2534_OK, ioctl_call(ch, BUS_IOCTL_CLEAR_RX_QUEUE));
    fake_can_stage_stale(0x7e8, 8, last);
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(J2534_EMPTY, read_message(ch));
    const uint8_t sf[] = {3, 1, 2, 3, 0, 0, 0, 0};
    fake_can_stage_stale(0x7e8, 8, sf);
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(0, read_message(ch));
    TEST_ASSERT_EQUAL_INT(7, res.message.data.size);
    TEST_ASSERT_EQUAL_MEM("\0\0\x07\xe8\x01\x02\x03", res.message.data.bytes, 7);
}

TEST(clear_tx_on_a_logical_channel_resets_its_segmented_transmit) {
    uint32_t ch = logical_at(connect_can(0), 0xe8, 0xe0, false);
    const uint8_t request[] = {0, 0, 7, 0xe0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10};
    queue(ch, J2534_ISOTP, J2534_PAD, request, sizeof(request));
    TEST_ASSERT_EQUAL_INT(0, call());
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(1, fake_can_sent_count());
    TEST_ASSERT_EQUAL_INT(J2534_OK, ioctl_call(ch, BUS_IOCTL_CLEAR_TX_QUEUE));
    const uint8_t fc[] = {0x30, 0, 0};
    fake_can_stage_stale(0x7e8, 3, fc);
    j2534_core_poll();
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(1, fake_can_sent_count());
    const uint8_t sf[] = {0, 0, 7, 0xe0, 1, 2};
    queue(ch, J2534_ISOTP, J2534_PAD, sf, sizeof(sf));
    TEST_ASSERT_EQUAL_INT(0, call());
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(2, fake_can_sent_count());
    TEST_ASSERT_EQUAL_INT(0x02, fake_can_sent(1)->data[0]);
    TEST_ASSERT_EQUAL_INT(1, fake_can_sent(1)->data[1]);
    TEST_ASSERT_EQUAL_INT(2, fake_can_sent(1)->data[2]);
}

TEST(programming_voltage_rejects_another_device_and_a_non_connector_one) {
    command(opendiag_Request_voltage_tag);
    req.command.voltage = (opendiag_Voltage){dev + 1, 1, 6, 12000};
    TEST_ASSERT_EQUAL_INT(J2534_DEVICE, call());
    req.command.voltage = (opendiag_Voltage){dev, 2, 6, 12000};
    TEST_ASSERT_EQUAL_INT(J2534_PIN, call());
}

TEST(fast_init_reply_that_overflows_the_response_buffer_is_full) {
    uint32_t kwp = kline_channel(J2534_ISO14230, 0);
    const uint8_t msg[] = {0x00, 0x03, 1, 2, 3};
    uint8_t reply[257] = {0};
    for (unsigned i = 0; i < sizeof(reply); i++)
        reply[i] = (uint8_t)i;
    fake_bus_kline_init_reply(reply, 256, 7);
    TEST_ASSERT_EQUAL_INT(J2534_OK,
                          ioctl_with_data(kwp, BUS_IOCTL_FAST_INIT, msg, 5));
    TEST_ASSERT_EQUAL_INT(255, res.data.size);
    TEST_ASSERT_EQUAL_MEM(reply, res.data.bytes, 255);
    fake_bus_kline_init_reply(reply, 257, 7);
    TEST_ASSERT_EQUAL_INT(J2534_FULL,
                          ioctl_with_data(kwp, BUS_IOCTL_FAST_INIT, msg, 5));
}
