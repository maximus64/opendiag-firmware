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

/* ------------------------------------------------------------------ *
 * Wire framing edges
 * ------------------------------------------------------------------ */

/** Builds one frame of any version, sequence and payload, CRC included. */
static size_t wc_frame(uint8_t *dst, unsigned version, unsigned op,
                       unsigned flags, uint32_t seq, unsigned offset,
                       const uint8_t *data, unsigned len) {
    memset(dst, 0, 20 + len);
    memcpy(dst, "J253", 4);
    dst[4] = (uint8_t)version;
    dst[5] = (uint8_t)op;
    dst[6] = (uint8_t)flags;
    j2534_put32(dst + 8, seq);
    dst[12] = (uint8_t)offset;
    dst[13] = (uint8_t)(offset >> 8);
    dst[14] = (uint8_t)len;
    dst[15] = (uint8_t)(len >> 8);
    if (len)
        memcpy(dst + 16, data, len);
    j2534_put32(dst + 16 + len, crc(dst + 4, 12 + len));
    return 20 + len;
}

/** The single frame the port holds, as the bytes the host would receive. */
static const uint8_t *wc_port(void) {
    return (const uint8_t *)fake_port_text(0);
}

/** Decodes the single response frame the port holds and returns its status. */
static uint32_t wc_port_response(void) {
    const uint8_t *d = wc_port();
    TEST_ASSERT_TRUE(fake_port_len(0) >= 20);
    unsigned len = d[14] | (unsigned)d[15] << 8;
    TEST_ASSERT_EQUAL_INT(20 + len, fake_port_len(0));
    pb_istream_t in = pb_istream_from_buffer(d + 16, len);
    memset(&res, 0, sizeof(res));
    TEST_ASSERT_TRUE(pb_decode(&in, opendiag_Response_fields, &res));
    return res.status;
}

TEST(wire_fetch_past_the_end_of_the_response_sends_nothing) {
    command(opendiag_Request_capabilities_tag);
    const unsigned op = req.which_command - 1;
    TEST_ASSERT_EQUAL_INT(0, wire_call());
    TEST_ASSERT_TRUE(res.has_capabilities);
    uint8_t f[256];
    size_t n = wc_frame(f, 1, op, 2, 77, 0xFFF0, NULL, 0);
    fake_port_reset();
    j2534_frontend.feed(f, n);
    TEST_ASSERT_EQUAL_INT(0, fake_port_len(0));
    /* The same fetch at offset zero is answered, so the nothing above was the
     * offset check and not a dead response. */
    n = wc_frame(f, 1, op, 2, 77, 0, NULL, 0);
    fake_port_reset();
    j2534_frontend.feed(f, n);
    TEST_ASSERT_TRUE(fake_port_len(0) > 20);
    TEST_ASSERT_EQUAL_INT(0, wc_port_response());
    TEST_ASSERT_TRUE(res.has_capabilities);
}

TEST(wire_frames_with_reserved_flag_bits_set_are_ignored) {
    /* ACK (4), response (128) and fetch-with-more (3): none is a request
     * fragment, and none may start or disturb one. */
    static const unsigned reserved[] = {4, 128, 3};
    uint8_t f[256];

    for (unsigned i = 0; i < sizeof(reserved) / sizeof(reserved[0]); i++) {
        size_t n = wc_frame(f, 1, 0, reserved[i], 77, 0, NULL, 0);
        fake_port_reset();
        j2534_frontend.feed(f, n);
        TEST_ASSERT_MSG(fake_port_len(0) == 0, "flags %u were answered",
                        reserved[i]);
    }
    command(opendiag_Request_capabilities_tag);
    TEST_ASSERT_EQUAL_INT(0, wire_call());
    TEST_ASSERT_TRUE(res.has_capabilities);
}

TEST(continuation_fragments_must_belong_to_the_request_in_progress) {
    command(opendiag_Request_capabilities_tag);
    const unsigned op = req.which_command - 1;
    pb_ostream_t enc = pb_ostream_from_buffer(encoded, sizeof(encoded));
    TEST_ASSERT_TRUE(pb_encode(&enc, opendiag_Request_fields, &req));
    TEST_ASSERT_EQUAL_INT(2, enc.bytes_written);
    uint8_t f[256];

    /* Nothing in progress: a continuation at a later offset is dropped. */
    size_t n = wc_frame(f, 1, op, 0, 77, 1, encoded + 1, 1);
    fake_port_reset();
    j2534_frontend.feed(f, n);
    TEST_ASSERT_EQUAL_INT(0, fake_port_len(0));

    /* The first fragment starts the request and is acknowledged at offset 1. */
    n = wc_frame(f, 1, op, 1, 77, 0, encoded, 1);
    fake_port_reset();
    j2534_frontend.feed(f, n);
    TEST_ASSERT_EQUAL_INT(20, fake_port_len(0));
    TEST_ASSERT_EQUAL_INT(0x84, wc_port()[6]);
    TEST_ASSERT_EQUAL_INT(1, wc_port()[12] | (wc_port()[13] << 8));

    /* Wrong offset, wrong sequence and wrong operation are each dropped. */
    n = wc_frame(f, 1, op, 0, 77, 5, encoded + 1, 1);
    fake_port_reset();
    j2534_frontend.feed(f, n);
    TEST_ASSERT_EQUAL_INT(0, fake_port_len(0));
    n = wc_frame(f, 1, op, 0, 78, 1, encoded + 1, 1);
    fake_port_reset();
    j2534_frontend.feed(f, n);
    TEST_ASSERT_EQUAL_INT(0, fake_port_len(0));
    n = wc_frame(f, 1, op + 1, 0, 77, 1, encoded + 1, 1);
    fake_port_reset();
    j2534_frontend.feed(f, n);
    TEST_ASSERT_EQUAL_INT(0, fake_port_len(0));

    /* The matching final fragment completes the request. */
    n = wc_frame(f, 1, op, 0, 77, 1, encoded + 1, 1);
    fake_port_reset();
    j2534_frontend.feed(f, n);
    TEST_ASSERT_EQUAL_INT(0, wc_port_response());
    TEST_ASSERT_TRUE(res.has_capabilities);
}

TEST(an_empty_continuation_fragment_is_refused_with_msg_status) {
    uint8_t f[256];
    /* MORE set with no data: the sender has promised more and given nothing. */
    size_t n = wc_frame(f, 1, 0, 1, 77, 0, NULL, 0);
    fake_port_reset();
    j2534_frontend.feed(f, n);
    /* A 20-byte header with a 2-byte response body: Response.status = MSG. */
    TEST_ASSERT_EQUAL_INT(22, fake_port_len(0));
    TEST_ASSERT_EQUAL_INT(0x80, wc_port()[6]);
    TEST_ASSERT_EQUAL_INT(J2534_MSG, wc_port_response());
}

TEST(a_request_longer_than_the_rpc_buffer_is_refused_before_execution) {
    static uint8_t data[J2534_FRAGMENT_MAX];
    uint8_t f[J2534_FRAGMENT_MAX + 20];
    const unsigned total = J2534_RPC_MAX - 10;
    unsigned offset = 0;
    const unsigned op = opendiag_Request_capabilities_tag - 1;

    while (offset < total) {
        unsigned n = total - offset < J2534_FRAGMENT_MAX
                         ? total - offset
                         : J2534_FRAGMENT_MAX;
        size_t len = wc_frame(f, 1, op, 1, 77, offset, data, n);
        fake_port_reset();
        j2534_frontend.feed(f, len);
        TEST_ASSERT_EQUAL_INT(20, fake_port_len(0));
        TEST_ASSERT_EQUAL_INT(0x84, wc_port()[6]);
        TEST_ASSERT_EQUAL_INT(offset + n,
                              wc_port()[12] | (wc_port()[13] << 8));
        offset += n;
    }

    /* Eleven more bytes would take the request to RPC_MAX + 1. */
    size_t len = wc_frame(f, 1, op, 0, 77, offset, data, 11);
    fake_port_reset();
    j2534_frontend.feed(f, len);
    TEST_ASSERT_EQUAL_INT(22, fake_port_len(0));
    TEST_ASSERT_EQUAL_INT(J2534_MSG, wc_port_response());

    /* The refusal abandons the request: a later fragment is not appended. */
    len = wc_frame(f, 1, op, 0, 77, offset, data, 1);
    fake_port_reset();
    j2534_frontend.feed(f, len);
    TEST_ASSERT_EQUAL_INT(0, fake_port_len(0));
}

TEST(frames_with_another_wire_version_are_discarded) {
    uint8_t f[256];
    command(opendiag_Request_capabilities_tag);
    const unsigned op = req.which_command - 1;
    pb_ostream_t enc = pb_ostream_from_buffer(encoded, sizeof(encoded));
    TEST_ASSERT_TRUE(pb_encode(&enc, opendiag_Request_fields, &req));
    size_t n = wc_frame(f, 2, op, 0, 77, 0, encoded, enc.bytes_written);
    fake_port_reset();
    j2534_frontend.feed(f, n);
    TEST_ASSERT_EQUAL_INT(0, fake_port_len(0));
    /* The stream resynchronises on the next correct frame. */
    TEST_ASSERT_EQUAL_INT(0, wire_call());
    TEST_ASSERT_TRUE(res.has_capabilities);
}

TEST(frames_claiming_more_than_one_fragment_are_discarded) {
    static uint8_t data[J2534_FRAGMENT_MAX + 1];
    uint8_t f[J2534_FRAGMENT_MAX + 1 + 20];
    size_t n = wc_frame(f, 1, 0, 0, 77, 0, data, sizeof(data));
    fake_port_reset();
    j2534_frontend.feed(f, n);
    TEST_ASSERT_EQUAL_INT(0, fake_port_len(0));
    command(opendiag_Request_capabilities_tag);
    TEST_ASSERT_EQUAL_INT(0, wire_call());
    TEST_ASSERT_TRUE(res.has_capabilities);
}

/* Last in the file: the registration it makes is kept for the rest of the
 * run, so it must not run before any test that expects the table as it was. */
TEST(a_front_end_name_already_taken_is_refused_and_not_replaced) {
    static const vif_frontend_t impostor = {.name = "j2534"};

    TEST_ASSERT_EQUAL_INT(ESP_OK, vif_frontend_register(&impostor));
    j2534_register();
    TEST_ASSERT_TRUE(vif_frontend_find("j2534") == &impostor);
    TEST_ASSERT_TRUE(vif_frontend_find("j2534") != &j2534_frontend);
}
