/* SPDX-License-Identifier: GPL-3.0-only */
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "bus.h"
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
#include "utility.h"

static opendiag_Request req;
static opendiag_Response res;
static uint8_t encoded[J2534_RPC_MAX], reply[J2534_RPC_MAX];
static size_t reply_len; /* the last call() answer, in bytes */
static uint32_t dev;
static uint32_t wire_call(void);

static void command(unsigned tag) {
    memset(&req, 0, sizeof(req));
    req.which_command = tag;
}
static uint32_t call(void) {
    pb_ostream_t output = pb_ostream_from_buffer(encoded, sizeof(encoded));
    TEST_ASSERT_TRUE(pb_encode(&output, opendiag_Request_fields, &req));
    size_t len = j2534_core_request(req.which_command - 1, 0, encoded,
                                    output.bytes_written, reply);
    reply_len = len;
    pb_istream_t input = pb_istream_from_buffer(reply, len);
    memset(&res, 0, sizeof(res));
    TEST_ASSERT_TRUE(pb_decode(&input, opendiag_Response_fields, &res));
    return res.status;
}
static uint32_t connect_can_at(uint32_t flags, uint32_t rate) {
    command(opendiag_Request_connect_tag);
    req.command.connect = (opendiag_Connect){.device = dev,
                                             .protocol = J2534_CAN,
                                             .flags = flags,
                                             .baudrate = rate,
                                             .connector = 1,
                                             .pins_count = 2,
                                             .pins = {6, 14}};
    TEST_ASSERT_EQUAL_INT(0, call());
    return res.id;
}
static uint32_t connect_can(uint32_t flags) {
    return connect_can_at(flags, 500000);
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
    idf_stub_heap_reset();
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
    /* Every receive ring the test opened has been given back. */
    TEST_ASSERT_EQUAL_INT(0, idf_stub_heap_live);
}
TEST(capabilities_are_explicit_about_limits) {
    command(opendiag_Request_capabilities_tag);
    TEST_ASSERT_EQUAL_INT(0, call());
    TEST_ASSERT_TRUE(res.has_capabilities);
    TEST_ASSERT_EQUAL_INT(4, res.capabilities.wire_version);
    TEST_ASSERT_EQUAL_INT(J2534_READ_BATCH_MAX,
                          res.capabilities.read_batch_max);
    TEST_ASSERT_EQUAL_INT(J2534_RX_CAN_RING_BYTES,
                          res.capabilities.rx_queue_bytes);
    TEST_ASSERT_EQUAL_INT(J2534_RX_RING_FLOOR_BYTES,
                          res.capabilities.rx_queue_min_bytes);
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
TEST(connect_listen_only_vendor_bit_maps_to_bus_config) {
    connect_can(0);
    TEST_ASSERT_FALSE(fake_can_last_listen_only());
    td_teardown();
    td_setup();
    connect_can(J2534_CONNECT_LISTEN_ONLY);
    TEST_ASSERT_TRUE(fake_can_last_listen_only());
    td_teardown();
    td_setup();
    /* The bit is CAN only: K-line still rejects it, as any unknown flag. */
    command(opendiag_Request_connect_tag);
    req.command.connect = (opendiag_Connect){.device = dev,
                                             .protocol = J2534_ISO9141,
                                             .flags = J2534_CONNECT_LISTEN_ONLY,
                                             .baudrate = 10400,
                                             .connector = 1,
                                             .pins_count = 2,
                                             .pins = {7, 15}};
    TEST_ASSERT_EQUAL_INT(J2534_FLAGS, call());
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
static uint32_t set_rate(uint32_t ch, uint32_t rate) {
    command(opendiag_Request_ioctl_tag);
    req.command.ioctl.target = ch;
    req.command.ioctl.id = 2;
    req.command.ioctl.config_count = 1;
    req.command.ioctl.config[0] =
        (opendiag_Config){.parameter = BUS_P_DATA_RATE, .value = rate};
    return call();
}
static uint32_t data_rate(uint32_t ch) {
    command(opendiag_Request_ioctl_tag);
    req.command.ioctl.target = ch;
    req.command.ioctl.id = 1;
    req.command.ioctl.config_count = 1;
    req.command.ioctl.config[0].parameter = BUS_P_DATA_RATE;
    TEST_ASSERT_EQUAL_INT(0, call());
    return res.config[0].value;
}
static void send_can_frame(uint32_t ch) {
    queue(ch, J2534_CAN, 0, (uint8_t *)"\0\0\x07\xdf", 4);
    TEST_ASSERT_EQUAL_INT(0, call());
    j2534_core_poll();
}
TEST(physical_can_retime_reopens_the_bus_at_the_new_rate) {
    uint32_t ch = connect_can_at(0, 250000);
    TEST_ASSERT_EQUAL_INT(0, set_rate(ch, 500000));
    TEST_ASSERT_EQUAL_INT(500000, fake_can_last_baud());
    TEST_ASSERT_EQUAL_INT(500000, data_rate(ch));
    send_can_frame(ch);
    TEST_ASSERT_EQUAL_INT(1, fake_can_sent_count());
}
TEST(physical_can_retime_to_the_same_rate_does_not_touch_the_bus) {
    uint32_t ch = connect_can_at(0, 500000);
    uint32_t setups = fake_can_setup_count();
    TEST_ASSERT_EQUAL_INT(0, set_rate(ch, 500000));
    TEST_ASSERT_EQUAL_INT(setups, fake_can_setup_count());
}
TEST(physical_can_retime_refuses_a_rate_the_driver_cannot_run) {
    uint32_t ch = connect_can_at(0, 500000);
    uint32_t setups = fake_can_setup_count();
    TEST_ASSERT_EQUAL_INT(J2534_VALUE, set_rate(ch, 400000));
    TEST_ASSERT_EQUAL_INT(setups, fake_can_setup_count());
    TEST_ASSERT_EQUAL_INT(500000, fake_can_last_baud());
    TEST_ASSERT_EQUAL_INT(500000, data_rate(ch));
}
TEST(physical_can_retime_accepts_50k_and_1m) {
    uint32_t ch = connect_can_at(0, 500000);
    TEST_ASSERT_EQUAL_INT(0, set_rate(ch, 1000000));
    TEST_ASSERT_EQUAL_INT(1000000, fake_can_last_baud());
    TEST_ASSERT_EQUAL_INT(0, set_rate(ch, 50000));
    TEST_ASSERT_EQUAL_INT(50000, fake_can_last_baud());
}
TEST(a_near_rate_is_reported_as_the_rate_the_bus_runs_at) {
    /* 500 kbit/s / 6 is asked for as 83334 and run at the table's 83333. */
    uint32_t ch = connect_can_at(0, 83334);
    TEST_ASSERT_EQUAL_INT(83333, fake_can_last_baud());
    TEST_ASSERT_EQUAL_INT(83333, data_rate(ch));

    TEST_ASSERT_EQUAL_INT(0, set_rate(ch, 33334));
    TEST_ASSERT_EQUAL_INT(33333, fake_can_last_baud());
    TEST_ASSERT_EQUAL_INT(33333, data_rate(ch));

    /* The same rate under another name is not a retime: the bus is not
     * reopened. */
    uint32_t setups = fake_can_setup_count();
    TEST_ASSERT_EQUAL_INT(0, set_rate(ch, 33333));
    TEST_ASSERT_EQUAL_INT(setups, fake_can_setup_count());
}

TEST(physical_can_retime_keeps_its_periodic_message_running) {
    uint32_t ch = connect_can_at(0, 500000);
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
    TEST_ASSERT_EQUAL_INT(0, set_rate(ch, 250000));
    uint32_t sent = fake_can_sent_count();
    fake_clock_advance_ms(10);
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(sent + 1, fake_can_sent_count());
    TEST_ASSERT_EQUAL_INT(250000, fake_can_last_baud());
    command(opendiag_Request_stop_periodic_tag);
    req.command.stop_periodic = (opendiag_Object){ch, id};
    TEST_ASSERT_EQUAL_INT(0, call());
}
TEST(physical_can_retime_is_refused_while_a_logical_channel_is_open) {
    uint32_t ch = connect_can_at(0, 500000);
    uint32_t child = logical(ch, false);
    uint32_t setups = fake_can_setup_count();
    TEST_ASSERT_EQUAL_INT(J2534_CONFLICT, set_rate(ch, 250000));
    TEST_ASSERT_EQUAL_INT(setups, fake_can_setup_count());
    TEST_ASSERT_EQUAL_INT(500000, fake_can_last_baud());
    TEST_ASSERT_EQUAL_INT(J2534_EMPTY, read_message(child));
}
TEST(physical_can_retime_that_fails_to_come_up_rolls_back_to_the_old_rate) {
    uint32_t ch = connect_can_at(0, 500000);
    fake_can_fail_next_setups(1);
    TEST_ASSERT_EQUAL_INT(J2534_VALUE, set_rate(ch, 250000));
    TEST_ASSERT_TRUE(fake_can_is_up());
    TEST_ASSERT_EQUAL_INT(500000, fake_can_last_baud());
    TEST_ASSERT_EQUAL_INT(500000, data_rate(ch));
    send_can_frame(ch);
    TEST_ASSERT_EQUAL_INT(1, fake_can_sent_count());
}
TEST(physical_can_retime_that_cannot_roll_back_leaves_the_channel_closed) {
    uint32_t ch = connect_can_at(0, 500000);
    fake_can_fail_next_setups(2);
    TEST_ASSERT_EQUAL_INT(J2534_FAILED, set_rate(ch, 250000));
    TEST_ASSERT_FALSE(fake_can_is_up());
    TEST_ASSERT_EQUAL_INT(J2534_CHANNEL, read_message(ch));
    queue(ch, J2534_CAN, 0, (uint8_t *)"\0\0\x07\xdf", 4);
    TEST_ASSERT_EQUAL_INT(J2534_CHANNEL, call());
    command(opendiag_Request_disconnect_tag);
    req.command.disconnect.id = ch;
    TEST_ASSERT_EQUAL_INT(0, call());
}
TEST(physical_can_retime_drops_a_queued_write_that_never_reached_the_bus) {
    uint32_t ch = connect_can_at(0, 500000);
    queue(ch, J2534_CAN, 0, (uint8_t *)"\0\0\x07\xdf", 4);
    TEST_ASSERT_EQUAL_INT(0, call());
    TEST_ASSERT_EQUAL_INT(0, set_rate(ch, 250000));
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(0, fake_can_sent_count());
    send_can_frame(ch);
    TEST_ASSERT_EQUAL_INT(1, fake_can_sent_count());
}
TEST(physical_can_retime_waits_for_a_pending_frame_before_closing_the_bus) {
    uint32_t ch = connect_can_at(0, 500000);
    fake_bus_tx_hold(true);
    queue(ch, J2534_CAN, 0, (uint8_t *)"\0\0\x07\xdf", 4);
    TEST_ASSERT_EQUAL_INT(0, call());
    j2534_core_poll();
    uint32_t setups = fake_can_setup_count();
    /* The held frame has not finished, so its transmit worker cannot be freed
     * yet. */
    TEST_ASSERT_EQUAL_INT(J2534_TIMEOUT, set_rate(ch, 250000));
    TEST_ASSERT_EQUAL_INT(setups, fake_can_setup_count());
    TEST_ASSERT_EQUAL_INT(500000, data_rate(ch));
    fake_bus_tx_hold(false);
    TEST_ASSERT_EQUAL_INT(0, set_rate(ch, 250000));
    TEST_ASSERT_EQUAL_INT(250000, fake_can_last_baud());
    uint32_t sent = fake_can_sent_count();
    send_can_frame(ch);
    TEST_ASSERT_EQUAL_INT(sent + 1, fake_can_sent_count());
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
TEST(physical_can_transmits_raw_frames_while_logical_channels_are_open) {
    uint32_t physical = connect_can(0);
    logical(physical, false);
    const uint8_t raw[] = {0, 0, 7, 0xdf, 2, 1, 0x0c};
    queue(physical, J2534_CAN, 0, raw, sizeof(raw));
    TEST_ASSERT_EQUAL_INT(J2534_OK, call());
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(1, fake_can_sent_count());
    TEST_ASSERT_EQUAL_INT(0x7df, fake_can_sent(0)->id);
    TEST_ASSERT_EQUAL_INT(3, fake_can_sent(0)->dlc);
    TEST_ASSERT_EQUAL_MEM(raw + 4, fake_can_sent(0)->data, 3);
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
/* FF plus five CFs; the flow control frame is staged by each test. */
static uint32_t queue_segmented(void) {
    uint32_t ch = logical(connect_can(0), false);
    uint8_t msg[4 + 40] = {0, 0, 7, 0xe0};
    for (unsigned i = 4; i < sizeof(msg); i++)
        msg[i] = (uint8_t)i;
    queue(ch, J2534_ISOTP, J2534_PAD, msg, sizeof(msg));
    TEST_ASSERT_EQUAL_INT(0, call());
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(1, fake_can_sent_count());
    return ch;
}
static void stage_flow_control(uint8_t block_size, uint8_t stmin) {
    const uint8_t fc[] = {0x30, block_size, stmin, 0, 0, 0, 0, 0};
    fake_can_stage_stale(0x7e8, 8, fc);
}
/* Microseconds from now until the core wants polling again; -1 for never. */
static int64_t next_wake_in_us(void) {
    uint32_t due;
    if (!j2534_core_next_wake(&due))
        return -1;
    return (int32_t)(due - (uint32_t)esp_timer_get_time());
}
TEST(nothing_to_do_asks_for_no_wakeup) {
    logical(connect_can(0), false);
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(-1, next_wake_in_us());
}
TEST(frames_beyond_the_receive_budget_ask_for_another_pass_now) {
    uint32_t p = connect_can(0);
    filter(p, 1, 0, 0);
    const uint8_t frame[8] = {1};
    for (int i = 0; i < 40; i++)
        fake_can_stage_stale(0x123, 8, frame);
    j2534_core_poll();
    uint32_t due;
    TEST_ASSERT_TRUE(j2534_core_next_wake(&due));
    TEST_ASSERT_TRUE((int32_t)(due - (uint32_t)esp_timer_get_time()) <= 0);
    j2534_core_poll();
    TEST_ASSERT_FALSE(j2534_core_next_wake(&due));
}
TEST(every_received_frame_counts_as_progress) {
    uint32_t p = connect_can(0);
    filter(p, 1, 0, 0);
    const uint8_t frame[8] = {1};
    uint32_t before = j2534_core_progress();
    fake_can_stage_stale(0x123, 8, frame);
    j2534_core_poll();
    TEST_ASSERT_TRUE(j2534_core_progress() != before);
    before = j2534_core_progress();
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(before, j2534_core_progress());
}
TEST(zero_stmin_sends_the_rest_of_the_message_as_one_train) {
    uint32_t ch = queue_segmented();
    stage_flow_control(0, 0);
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(6, fake_can_sent_count());
    for (int i = 1; i < 6; i++)
        TEST_ASSERT_EQUAL_INT(0x20 + i, fake_can_sent(i)->data[0]);
    TEST_ASSERT_EQUAL_INT(43, fake_can_sent(5)->data[6]);
    TEST_ASSERT_EQUAL_INT(0, read_message(ch));
    TEST_ASSERT_EQUAL_INT(J2534_TX_SUCCESS, res.message.rx_status);
    TEST_ASSERT_EQUAL_INT(-1, next_wake_in_us());
}
static void assert_wakes_for_stmin(uint8_t stmin, int64_t separation_us) {
    queue_segmented();
    stage_flow_control(0, stmin);
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(2, fake_can_sent_count());
    int64_t wait = next_wake_in_us();
    TEST_ASSERT_TRUE(wait > separation_us - 50 && wait <= separation_us);
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(2, fake_can_sent_count());
    fake_clock_advance_ms(separation_us / 1000 + 1);
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(3, fake_can_sent_count());
    TEST_ASSERT_EQUAL_INT(0x22, fake_can_sent(2)->data[0]);
}
TEST(next_wake_is_the_peers_stmin_after_a_consecutive_frame) {
    assert_wakes_for_stmin(5, 5000);
}
TEST(next_wake_honours_sub_millisecond_stmin) {
    assert_wakes_for_stmin(0xf5, 500);
}
TEST(stmin_runs_from_when_the_frame_left_not_when_it_was_collected) {
    queue_segmented();
    stage_flow_control(0, 5);
    fake_can_tx_end_lag_us(300);
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(2, fake_can_sent_count());
    int64_t wait = next_wake_in_us();
    TEST_ASSERT_TRUE(wait > 4650 && wait <= 4700);
}
/* A long message after a zero STmin flow control: the frames of the first
 * train, which must fit the time budget at @p rate. */
static int first_train_at(uint32_t rate) {
    uint32_t ch = logical(connect_can_at(0, rate), false);
    uint8_t msg[4 + 300] = {0, 0, 7, 0xe0};
    queue(ch, J2534_ISOTP, J2534_PAD, msg, sizeof(msg));
    TEST_ASSERT_EQUAL_INT(0, call());
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(1, fake_can_sent_count());
    stage_flow_control(0, 0);
    j2534_core_poll();
    return fake_can_sent_count() - 1;
}
/* 11-bit, eight bytes, worst-case stuffing: 135 bits. */
TEST(a_train_holds_the_bus_for_at_most_four_milliseconds_at_500k) {
    TEST_ASSERT_EQUAL_INT(14, first_train_at(500000));
}
TEST(a_train_holds_the_bus_for_at_most_four_milliseconds_at_125k) {
    TEST_ASSERT_EQUAL_INT(3, first_train_at(125000));
}
TEST(a_frame_longer_than_the_budget_goes_out_alone) {
    TEST_ASSERT_EQUAL_INT(1, first_train_at(50000));
}
TEST(trains_follow_each_other_until_the_message_is_sent) {
    uint32_t ch = logical(connect_can(0), false);
    uint8_t msg[4 + 300] = {0, 0, 7, 0xe0};
    queue(ch, J2534_ISOTP, J2534_PAD, msg, sizeof(msg));
    TEST_ASSERT_EQUAL_INT(0, call());
    j2534_core_poll();
    stage_flow_control(0, 0);
    for (int i = 0; i < 10 && fake_can_sent_count() < 43; i++)
        j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(43, fake_can_sent_count());
    TEST_ASSERT_EQUAL_INT(0x2a, fake_can_sent(42)->data[0]);
    TEST_ASSERT_EQUAL_INT(0, read_message(ch));
    TEST_ASSERT_EQUAL_INT(J2534_TX_SUCCESS, res.message.rx_status);
}
TEST(a_train_stops_at_the_block_size_and_waits_for_the_n_bs_timeout) {
    queue_segmented();
    stage_flow_control(2, 0);
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(3, fake_can_sent_count());
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(3, fake_can_sent_count());
    int64_t wait = next_wake_in_us();
    TEST_ASSERT_TRUE(wait > 999000 && wait <= 1000000);
    stage_flow_control(2, 0);
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(5, fake_can_sent_count());
    TEST_ASSERT_EQUAL_INT(0x23, fake_can_sent(3)->data[0]);
    TEST_ASSERT_EQUAL_INT(0x24, fake_can_sent(4)->data[0]);
}
TEST(a_frame_failing_mid_train_fails_the_message_once_and_sends_no_more) {
    uint32_t ch = queue_segmented();
    stage_flow_control(0, 0);
    fake_can_fail_send_after(2);
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(3, fake_can_sent_count());
    TEST_ASSERT_EQUAL_INT(0, read_message(ch));
    TEST_ASSERT_EQUAL_INT(J2534_TX_FAILED, res.message.rx_status);
    TEST_ASSERT_EQUAL_INT(J2534_EMPTY, read_message(ch));
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(3, fake_can_sent_count());
    TEST_ASSERT_EQUAL_INT(-1, next_wake_in_us());
}
TEST(every_frame_of_a_train_is_echoed_in_order) {
    uint32_t p = connect_can(0);
    filter(p, 1, 0, 0);
    command(opendiag_Request_ioctl_tag);
    req.command.ioctl.target = p;
    req.command.ioctl.id = 2;
    req.command.ioctl.config_count = 1;
    req.command.ioctl.config[0] =
        (opendiag_Config){.parameter = 0x31, .value = 1};
    TEST_ASSERT_EQUAL_INT(0, call());
    uint32_t ch = logical(p, false);
    uint8_t msg[4 + 40] = {0, 0, 7, 0xe0};
    queue(ch, J2534_ISOTP, J2534_PAD, msg, sizeof(msg));
    TEST_ASSERT_EQUAL_INT(0, call());
    j2534_core_poll();
    stage_flow_control(0, 0);
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(6, fake_can_sent_count());
    uint8_t expected = 0x10, echoes = 0;
    uint32_t previous = 0;
    while (read_message(p) == 0) {
        if (!(res.message.rx_status & J2534_TX_MSG))
            continue;
        TEST_ASSERT_EQUAL_INT(expected, res.message.data.bytes[4]);
        TEST_ASSERT_TRUE((int32_t)(res.message.timestamp_us - previous) >= 0);
        previous = res.message.timestamp_us;
        expected = expected == 0x10 ? 0x21 : expected + 1;
        echoes++;
    }
    TEST_ASSERT_EQUAL_INT(6, echoes);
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
    size_t n = j2534_core_request(3, 0, truncated, sizeof(truncated), reply);
    pb_istream_t in = pb_istream_from_buffer(reply, n);
    TEST_ASSERT_TRUE(pb_decode(&in, opendiag_Response_fields, &res));
    TEST_ASSERT_EQUAL_INT(J2534_MSG, res.status);
    const uint8_t open[] = {0x12, 0};
    n = j2534_core_request(3, 0, open, sizeof(open), reply);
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
    int64_t wait = next_wake_in_us();
    TEST_ASSERT_TRUE(wait > 9900 && wait <= 10000);
    fake_clock_advance_ms(10);
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(2, fake_can_sent_count());
    command(opendiag_Request_stop_periodic_tag);
    req.command.stop_periodic = (opendiag_Object){ch, id};
    TEST_ASSERT_EQUAL_INT(0, call());
    TEST_ASSERT_EQUAL_INT(-1, next_wake_in_us());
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
    char want[96];
    const char *text;
    uint32_t ch = connect_can(0);
    filter(ch, 1, 0, 0);
    const uint8_t data[8] = {0};

    idf_stub_log_capture_start();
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
    text = idf_stub_log_capture_stop();
    TEST_ASSERT_TRUE(saw_overflow);
    /* One line for each report to the host, with the channel and the count. */
    snprintf(want, sizeof(want),
             "W (J2534) receive ring overflow reported to host: channel %lu, ",
             (unsigned long)ch);
    TEST_ASSERT_NOT_NULL(strstr(text, want));
    TEST_ASSERT_NOT_NULL(
        strstr(text, "messages dropped since the last report\n"));
    TEST_ASSERT_NULL(strstr(text, "bus driver"));
}
/* Frames the bus driver lost never reached the ring, so the warning must not
 * send the reader looking at the ring: it was not full and dropped nothing. */
TEST(a_loss_in_the_bus_driver_is_not_reported_as_a_ring_overflow) {
    char want[128];
    const char *text;
    uint32_t ch = connect_can(0);
    const uint8_t data[8] = {0};

    filter(ch, 1, 0, 0);
    snprintf(want, sizeof(want),
             "W (J2534) bus driver loss reported to host: channel %lu, 1 loss "
             "events since the last report\n",
             (unsigned long)ch);

    /* Told by the mark on the next message stored. */
    idf_stub_log_capture_start();
    fake_can_stage_stale_status(0x100, 8, data, BUS_RX_BUFFER_OVERFLOW);
    j2534_core_poll();
    text = idf_stub_log_capture_stop();
    TEST_ASSERT_EQUAL_STRING(want, text);
    TEST_ASSERT_EQUAL_INT(0, read_message(ch));
    TEST_ASSERT_EQUAL_INT(J2534_RX_OVERFLOW, res.message.rx_status);

    /* Told by an empty read, once. */
    idf_stub_log_capture_start();
    fake_can_stage_stale_status(0x100, 0, data, BUS_RX_BUFFER_OVERFLOW);
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(J2534_OVERFLOW, read_message(ch));
    TEST_ASSERT_EQUAL_INT(J2534_EMPTY, read_message(ch));
    text = idf_stub_log_capture_stop();
    TEST_ASSERT_EQUAL_STRING(want, text);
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
TEST(all_bytebus_protocols_strip_the_checksum_when_enabled) {
    const uint32_t protocols[] = {J2534_VPW, J2534_PWM, J2534_ISO9141,
                                  J2534_ISO14230};
    const fake_bus_id_t buses[] = {FAKE_BUS_J1850_VPW, FAKE_BUS_J1850_PWM,
                                   FAKE_BUS_KLINE, FAKE_BUS_KLINE};
    const uint8_t raw[] = {0x48, 0x6b, 0x10, 0x41, 0, 0xaa};
    for (unsigned i = 0; i < 4; i++) {
        command(opendiag_Request_connect_tag);
        req.command.connect =
            (opendiag_Connect){.device = dev,
                               .protocol = protocols[i],
                               .baudrate = i == 1 ? 41600 : 10400,
                               .connector = 1,
                               .pins_count = i == 0 ? 1 : 2,
                               .pins = {i < 2 ? 2 : 7, i < 2 ? 10 : 15}};
        TEST_ASSERT_EQUAL_INT(J2534_OK, call());
        uint32_t channel = res.id;
        filter(channel, 1, 0, 0);
        fake_bus_stage_stale(buses[i], raw, sizeof(raw));
        j2534_core_poll();
        TEST_ASSERT_EQUAL_INT(J2534_OK, read_message(channel));
        TEST_ASSERT_EQUAL_INT(sizeof(raw) - 1, res.message.data.size);
        TEST_ASSERT_EQUAL_MEM(raw, res.message.data.bytes, sizeof(raw) - 1);
        command(opendiag_Request_disconnect_tag);
        req.command.disconnect.id = channel;
        TEST_ASSERT_EQUAL_INT(J2534_OK, call());
    }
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

static uint32_t voltage_status(unsigned pin, uint32_t millivolts) {
    command(opendiag_Request_voltage_tag);
    req.command.voltage = (opendiag_Voltage){dev, 1, pin, millivolts};
    return call();
}

TEST(can_connect_conflicts_only_with_its_own_pins) {
    const unsigned pins[] = {6, 14};
    for (unsigned i = 0; i < 2; i++) {
        TEST_ASSERT_EQUAL_INT(J2534_OK, voltage_status(pins[i], 12000));
        command(opendiag_Request_connect_tag);
        req.command.connect = (opendiag_Connect){.device = dev,
                                                 .protocol = J2534_CAN,
                                                 .baudrate = 500000,
                                                 .connector = 1,
                                                 .pins_count = 2,
                                                 .pins = {6, 14}};
        TEST_ASSERT_EQUAL_INT(J2534_CONFLICT, call());
        TEST_ASSERT_FALSE(fake_can_is_up());
        TEST_ASSERT_EQUAL_INT(1, fake_board_hs_state(pins[i]));
        TEST_ASSERT_EQUAL_INT(J2534_OK, voltage_status(pins[i], UINT32_MAX));
    }
    TEST_ASSERT_EQUAL_INT(J2534_OK, voltage_status(13, 12000));
    uint32_t physical = connect_can(0);
    logical(physical, false);
    TEST_ASSERT_EQUAL_INT(1, fake_board_hs_state(13));
    TEST_ASSERT_EQUAL_INT(J2534_OK, voltage_status(6, UINT32_MAX));
    TEST_ASSERT_EQUAL_INT(J2534_OK, voltage_status(14, UINT32_MAX));
    TEST_ASSERT_TRUE(fake_can_is_up());
}

TEST(programming_voltage_reports_foreign_generator_and_pin_ownership) {
    TEST_ASSERT_EQUAL_INT(
        ESP_OK, vif_pin_set(VIF_OWNER_SHELL, 13, VIF_PIN_VOLTAGE, 12000));
    TEST_ASSERT_EQUAL_INT(J2534_VOLTAGE_IN_USE, voltage_status(12, 12000));
    TEST_ASSERT_EQUAL_INT(J2534_PIN_IN_USE, voltage_status(13, 12000));
    TEST_ASSERT_EQUAL_INT(J2534_PIN_IN_USE, voltage_status(13, UINT32_MAX));
    TEST_ASSERT_EQUAL_INT(1, fake_board_hs_state(13));
    TEST_ASSERT_EQUAL_INT(ESP_OK,
                          vif_pin_set(VIF_OWNER_SHELL, 13, VIF_PIN_OFF, 0));
    TEST_ASSERT_EQUAL_INT(J2534_OK, voltage_status(12, 12000));
    TEST_ASSERT_EQUAL_INT(J2534_VOLTAGE_IN_USE, voltage_status(13, 12000));
}

static uint32_t kline_connect_status(uint32_t protocol, bool k_only) {
    command(opendiag_Request_connect_tag);
    req.command.connect = (opendiag_Connect){.device = dev,
                                             .protocol = protocol,
                                             .flags = k_only ? J2534_K_ONLY : 0,
                                             .baudrate = 10400,
                                             .connector = 1,
                                             .pins_count = k_only ? 1 : 2,
                                             .pins = {7, 15}};
    return call();
}

TEST(k_only_allows_ground_on_pin_15_in_both_orders) {
    const uint32_t protocols[] = {J2534_ISO9141, J2534_ISO14230};
    for (unsigned i = 0; i < 2; i++) {
        for (unsigned ground_first = 0; ground_first < 2; ground_first++) {
            if (ground_first)
                TEST_ASSERT_EQUAL_INT(J2534_OK,
                                      voltage_status(15, UINT32_MAX - 1));
            TEST_ASSERT_EQUAL_INT(J2534_OK,
                                  kline_connect_status(protocols[i], true));
            uint32_t channel = res.id;
            TEST_ASSERT_EQUAL_INT(J2534_OK, voltage_status(15, UINT32_MAX - 1));
            TEST_ASSERT_EQUAL_INT(1, fake_board_ls_state(15));
            command(opendiag_Request_disconnect_tag);
            req.command.disconnect.id = channel;
            TEST_ASSERT_EQUAL_INT(J2534_OK, call());
            TEST_ASSERT_EQUAL_INT(J2534_OK, voltage_status(15, UINT32_MAX));
        }
    }
}

TEST(l_line_and_pin_15_ground_conflict_in_both_orders) {
    const uint32_t protocols[] = {J2534_ISO9141, J2534_ISO14230};
    for (unsigned i = 0; i < 2; i++) {
        TEST_ASSERT_EQUAL_INT(J2534_OK, voltage_status(15, UINT32_MAX - 1));
        TEST_ASSERT_EQUAL_INT(J2534_CONFLICT,
                              kline_connect_status(protocols[i], false));
        TEST_ASSERT_FALSE(fake_bus_is_up(FAKE_BUS_KLINE));
        TEST_ASSERT_EQUAL_INT(1, fake_board_ls_state(15));
        TEST_ASSERT_EQUAL_INT(J2534_OK, voltage_status(15, UINT32_MAX));
        TEST_ASSERT_EQUAL_INT(J2534_OK,
                              kline_connect_status(protocols[i], false));
        uint32_t channel = res.id;
        TEST_ASSERT_EQUAL_INT(J2534_PIN_IN_USE,
                              voltage_status(15, UINT32_MAX - 1));
        TEST_ASSERT_EQUAL_INT(0, fake_board_ls_state(15));
        command(opendiag_Request_disconnect_tag);
        req.command.disconnect.id = channel;
        TEST_ASSERT_EQUAL_INT(J2534_OK, call());
    }
}

TEST(connect_distinguishes_resource_count_from_wrong_pins) {
    command(opendiag_Request_connect_tag);
    req.command.connect = (opendiag_Connect){.device = dev,
                                             .protocol = J2534_CAN,
                                             .baudrate = 500000,
                                             .connector = 1,
                                             .pins_count = 0,
                                             .pins = {6, 14}};
    TEST_ASSERT_EQUAL_INT(J2534_CONFLICT, call());
    req.command.connect.pins_count = 1;
    TEST_ASSERT_EQUAL_INT(J2534_CONFLICT, call());
    req.command.connect.pins_count = 2;
    req.command.connect.pins[1] = 13;
    TEST_ASSERT_EQUAL_INT(J2534_PIN, call());
    TEST_ASSERT_FALSE(fake_can_is_up());
}

TEST(programming_voltage_rejects_pin_9_ground_even_on_modified_boards) {
    command(opendiag_Request_voltage_tag);
    req.command.voltage = (opendiag_Voltage){dev, 1, 9, UINT32_MAX - 1};
    TEST_ASSERT_EQUAL_INT(J2534_PIN, call());
    TEST_ASSERT_FALSE(vif_any_pin_active());
}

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
static size_t frame_seq(uint8_t *dst, unsigned op, unsigned flags,
                        uint32_t sequence, unsigned offset, const uint8_t *data,
                        unsigned len) {
    memset(dst, 0, 20 + len);
    memcpy(dst, "J253", 4);
    dst[4] = 1;
    dst[5] = op;
    dst[6] = flags;
    j2534_put32(dst + 8, sequence);
    dst[12] = offset;
    dst[13] = offset >> 8;
    dst[14] = len;
    dst[15] = len >> 8;
    memcpy(dst + 16, data, len);
    j2534_put32(dst + 16 + len, crc(dst + 4, 12 + len));
    return 20 + len;
}
static size_t frame(uint8_t *dst, unsigned op, unsigned flags, unsigned offset,
                    const uint8_t *data, unsigned len) {
    return frame_seq(dst, op, flags, 77, offset, data, len);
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

/* The discard after the idle gap is a warning, so it prints whether or not the
 * trace is on. The gap is measured when the next byte arrives. */
TEST(a_partial_frame_discarded_after_idle_is_reported) {
    uint8_t partial[212];
    const uint8_t data[192] = {0};
    const char *text;

    frame(partial, 0, 0, 0, data, sizeof(data));
    idf_stub_log_capture_start();
    j2534_frontend.feed(partial, 17);
    fake_clock_advance_ms(2100);
    j2534_frontend.feed(partial, 1);
    text = idf_stub_log_capture_stop();

    TEST_ASSERT_NOT_NULL(strstr(
        text, "W (J2534_WIRE) frame discarded after 2100 ms without input: 17 "
              "bytes\n"));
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
TEST(a_flash_block_request_travels_in_one_wire_frame) {
    static uint8_t f[J2534_WIRE_FRAME_MAX];
    uint32_t ch = logical(connect_can(0), false);
    uint8_t data[4 + 258] = {0, 0, 7, 0xe0, 0x36, 1};
    queue(ch, J2534_ISOTP, J2534_PAD, data, sizeof(data));
    pb_ostream_t enc = pb_ostream_from_buffer(encoded, sizeof(encoded));
    TEST_ASSERT_TRUE(pb_encode(&enc, opendiag_Request_fields, &req));
    size_t n = frame(f, 15, 0, 0, encoded, enc.bytes_written);
    fake_port_reset();
    j2534_frontend.feed(f, n);
    TEST_ASSERT_EQUAL_INT(0x80, (uint8_t)fake_port_text(0)[6]);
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
 * Reads and selects that wait on the device
 * ------------------------------------------------------------------ */

/* Sends req; false when it was answered at once, with the answer in res. */
static bool request_is_held(void) {
    pb_ostream_t output = pb_ostream_from_buffer(encoded, sizeof(encoded));
    TEST_ASSERT_TRUE(pb_encode(&output, opendiag_Request_fields, &req));
    size_t len = j2534_core_request(req.which_command - 1, 0, encoded,
                                    output.bytes_written, reply);
    if (len == J2534_CORE_HELD)
        return true;
    pb_istream_t input = pb_istream_from_buffer(reply, len);
    memset(&res, 0, sizeof(res));
    TEST_ASSERT_TRUE(pb_decode(&input, opendiag_Response_fields, &res));
    return false;
}
/* The held request's answer after one poll; false while it still waits. */
static bool poll_held(void) {
    size_t len;
    j2534_core_poll();
    if (!j2534_core_take_held(reply, &len))
        return false;
    pb_istream_t input = pb_istream_from_buffer(reply, len);
    memset(&res, 0, sizeof(res));
    TEST_ASSERT_TRUE(pb_decode(&input, opendiag_Response_fields, &res));
    return true;
}
static void read_waiting(uint32_t ch, uint32_t timeout_ms) {
    command(opendiag_Request_read_tag);
    req.command.read = (opendiag_Read){.id = ch, .timeout_ms = timeout_ms};
}
static const uint8_t single_frame[] = {3, 0x41, 0x0c, 0x55, 0, 0, 0, 0};

/* Sends a 5 s read on @p ch over the wire; it is held, so nothing comes back.
 */
static void send_held_read(uint32_t ch) {
    static uint8_t f[J2534_WIRE_FRAME_MAX];
    read_waiting(ch, 5000);
    pb_ostream_t enc = pb_ostream_from_buffer(encoded, sizeof(encoded));
    TEST_ASSERT_TRUE(pb_encode(&enc, opendiag_Request_fields, &req));
    fake_port_reset();
    j2534_frontend.feed(f, frame(f, opendiag_Request_read_tag - 1, 0, 0,
                                 encoded, enc.bytes_written));
    j2534_frontend.poll();
    TEST_ASSERT_EQUAL_INT(0, fake_port_len(0));
}
static void send_wake(uint32_t sequence) {
    uint8_t f[20];
    j2534_frontend.feed(f, frame_seq(f, opendiag_Request_read_tag - 1, 8,
                                     sequence, 0, NULL, 0));
    j2534_frontend.poll();
}
TEST(a_wake_ends_a_held_read_as_if_its_timeout_ran_out) {
    send_held_read(logical(connect_can(0), false));
    send_wake(77);
    TEST_ASSERT_TRUE(fake_port_len(0) > 20);
    const uint8_t *answer = (const uint8_t *)fake_port_text(0);
    TEST_ASSERT_EQUAL_INT(0x80, answer[6]);
    pb_istream_t input = pb_istream_from_buffer(answer + 16, answer[14]);
    memset(&res, 0, sizeof(res));
    TEST_ASSERT_TRUE(pb_decode(&input, opendiag_Response_fields, &res));
    TEST_ASSERT_EQUAL_INT(J2534_EMPTY, res.status);
}
TEST(a_wake_for_another_request_leaves_the_held_one_waiting) {
    send_held_read(logical(connect_can(0), false));
    send_wake(76);
    TEST_ASSERT_EQUAL_INT(0, fake_port_len(0));
    uint32_t due;
    TEST_ASSERT_TRUE(j2534_core_next_wake(&due));
    TEST_ASSERT_TRUE((int32_t)(due - (uint32_t)esp_timer_get_time()) > 4000000);
}

TEST(a_read_without_timeout_answers_empty_at_once) {
    uint32_t ch = logical(connect_can(0), false);
    read_waiting(ch, 0);
    TEST_ASSERT_FALSE(request_is_held());
    TEST_ASSERT_EQUAL_INT(J2534_EMPTY, res.status);
}
TEST(a_read_with_timeout_is_answered_when_the_message_arrives) {
    uint32_t ch = logical(connect_can(0), false);
    read_waiting(ch, 100);
    TEST_ASSERT_TRUE(request_is_held());
    TEST_ASSERT_FALSE(poll_held());
    int64_t wait = next_wake_in_us();
    TEST_ASSERT_TRUE(wait > 99000 && wait <= 100000);
    fake_clock_advance_ms(40);
    fake_can_stage_stale(0x7e8, 8, single_frame);
    TEST_ASSERT_TRUE(poll_held());
    TEST_ASSERT_EQUAL_INT(0, res.status);
    TEST_ASSERT_EQUAL_MEM("\0\0\x07\xe8\x41\x0c\x55", res.message.data.bytes,
                          7);
    TEST_ASSERT_EQUAL_INT(-1, next_wake_in_us());
    TEST_ASSERT_FALSE(poll_held());
}
TEST(a_message_already_queued_is_read_without_holding) {
    uint32_t ch = logical(connect_can(0), false);
    fake_can_stage_stale(0x7e8, 8, single_frame);
    j2534_core_poll();
    read_waiting(ch, 100);
    TEST_ASSERT_FALSE(request_is_held());
    TEST_ASSERT_EQUAL_INT(0, res.status);
    TEST_ASSERT_EQUAL_INT(1, res.count);
}
TEST(a_held_read_answers_empty_at_its_deadline) {
    uint32_t ch = logical(connect_can(0), false);
    read_waiting(ch, 100);
    TEST_ASSERT_TRUE(request_is_held());
    fake_clock_advance_ms(99);
    TEST_ASSERT_FALSE(poll_held());
    fake_clock_advance_ms(1);
    TEST_ASSERT_TRUE(poll_held());
    TEST_ASSERT_EQUAL_INT(J2534_EMPTY, res.status);
}
TEST(a_held_read_reports_its_channel_going_away) {
    uint32_t p = connect_can(0), ch = logical(p, false);
    read_waiting(ch, 100);
    TEST_ASSERT_TRUE(request_is_held());
    TEST_ASSERT_EQUAL_INT(ESP_OK, vif_bus_release_all(VIF_OWNER_LINK));
    TEST_ASSERT_TRUE(poll_held());
    TEST_ASSERT_EQUAL_INT(J2534_CHANNEL, res.status);
}
TEST(cancelling_or_stopping_drops_a_held_request) {
    uint32_t ch = logical(connect_can(0), false);
    read_waiting(ch, 100);
    TEST_ASSERT_TRUE(request_is_held());
    j2534_core_cancel_held();
    fake_can_stage_stale(0x7e8, 8, single_frame);
    TEST_ASSERT_FALSE(poll_held());
    TEST_ASSERT_EQUAL_INT(-1, next_wake_in_us());
    read_waiting(ch, 100);
    TEST_ASSERT_FALSE(request_is_held());
    TEST_ASSERT_EQUAL_INT(0, res.status);
    read_waiting(ch, 100);
    TEST_ASSERT_TRUE(request_is_held());
    j2534_core_stop();
    TEST_ASSERT_FALSE(poll_held());
}
TEST(waits_are_capped_at_the_j2534_maximum) {
    uint32_t ch = logical(connect_can(0), false);
    read_waiting(ch, 60000);
    TEST_ASSERT_TRUE(request_is_held());
    int64_t wait = next_wake_in_us();
    TEST_ASSERT_TRUE(wait > 29999000 && wait <= 30000000);
}
TEST(a_select_waits_for_its_threshold_of_readable_channels) {
    uint32_t one = logical(connect_can(0), false);
    req.command.logical_connect.local_address.bytes[3] = 0xe9;
    req.command.logical_connect.remote_address.bytes[3] = 0xe1;
    TEST_ASSERT_EQUAL_INT(0, call());
    uint32_t two = res.id;
    command(opendiag_Request_select_tag);
    req.command.select = (opendiag_Select){.type = 1,
                                           .channels_count = 2,
                                           .channels = {one, two},
                                           .threshold = 2,
                                           .timeout_ms = 100};
    TEST_ASSERT_TRUE(request_is_held());
    fake_can_stage_stale(0x7e8, 8, single_frame);
    TEST_ASSERT_FALSE(poll_held());
    fake_can_stage_stale(0x7e9, 8, single_frame);
    TEST_ASSERT_TRUE(poll_held());
    TEST_ASSERT_EQUAL_INT(0, res.status);
    TEST_ASSERT_EQUAL_INT(2, res.channels_count);
}
TEST(a_select_without_threshold_or_timeout_answers_at_once) {
    uint32_t ch = logical(connect_can(0), false);
    command(opendiag_Request_select_tag);
    req.command.select = (opendiag_Select){
        .type = 1, .channels_count = 1, .channels = {ch}, .timeout_ms = 100};
    TEST_ASSERT_FALSE(request_is_held());
    req.command.select.threshold = 1;
    req.command.select.timeout_ms = 0;
    TEST_ASSERT_FALSE(request_is_held());
}
TEST(a_held_select_times_out_with_the_channels_that_are_readable) {
    uint32_t ch = logical(connect_can(0), false);
    command(opendiag_Request_select_tag);
    req.command.select = (opendiag_Select){.type = 1,
                                           .channels_count = 1,
                                           .channels = {ch},
                                           .threshold = 1,
                                           .timeout_ms = 20};
    TEST_ASSERT_TRUE(request_is_held());
    fake_clock_advance_ms(20);
    TEST_ASSERT_TRUE(poll_held());
    TEST_ASSERT_EQUAL_INT(0, res.status);
    TEST_ASSERT_EQUAL_INT(0, res.channels_count);
}
TEST(the_wire_answers_a_held_read_from_poll_and_drops_it_for_a_new_request) {
    uint32_t ch = logical(connect_can(0), false);
    uint8_t f[212];
    read_waiting(ch, 100);
    pb_ostream_t enc = pb_ostream_from_buffer(encoded, sizeof(encoded));
    TEST_ASSERT_TRUE(pb_encode(&enc, opendiag_Request_fields, &req));
    size_t n =
        frame(f, req.which_command - 1, 0, 0, encoded, enc.bytes_written);
    fake_port_reset();
    j2534_frontend.feed(f, n);
    j2534_frontend.poll();
    TEST_ASSERT_EQUAL_INT(0, fake_port_len(0));
    fake_can_stage_stale(0x7e8, 8, single_frame);
    j2534_frontend.poll();
    TEST_ASSERT_TRUE(fake_port_len(0) > 20);
    TEST_ASSERT_EQUAL_INT(0x80, (uint8_t)fake_port_text(0)[6]);

    /* A second held read, abandoned for a different request. */
    read_waiting(ch, 100);
    enc = pb_ostream_from_buffer(encoded, sizeof(encoded));
    TEST_ASSERT_TRUE(pb_encode(&enc, opendiag_Request_fields, &req));
    n = frame(f, req.which_command - 1, 0, 0, encoded, enc.bytes_written);
    fake_port_reset();
    j2534_frontend.feed(f, n);
    TEST_ASSERT_EQUAL_INT(0, fake_port_len(0));
    command(opendiag_Request_read_tag);
    req.command.read.id = ch;
    TEST_ASSERT_EQUAL_INT(J2534_EMPTY, wire_call());
    fake_port_reset();
    fake_can_stage_stale(0x7e8, 8, single_frame);
    j2534_frontend.poll();
    TEST_ASSERT_EQUAL_INT(0, fake_port_len(0));
}

/* ------------------------------------------------------------------ *
 * Receive rings, batched reads and the rev 4 wire
 * ------------------------------------------------------------------ */

/* Stages @p count frames, ids first_id upward, a millisecond apart, and polls
 * them in, 32 at a time as the live queue of the fake bus allows. */
static void receive_frames(uint32_t first_id, unsigned count) {
    for (unsigned i = 0; i < count; i++) {
        uint8_t data[8] = {(uint8_t)i, (uint8_t)(i >> 8), 3, 4, 5, 6, 7, 8};

        fake_clock_advance_ms(1);
        fake_can_stage_stale(first_id + i, 8, data);
        if (i % 32 == 31)
            j2534_core_poll();
    }
    j2534_core_poll();
}
static uint32_t read_up_to(uint32_t ch, uint32_t max) {
    command(opendiag_Request_read_tag);
    req.command.read.id = ch;
    req.command.read.max_messages = max;
    return call();
}
static uint32_t be32_of(const uint8_t *p) {
    return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 |
           p[3];
}
static uint32_t frame_id(const opendiag_RxFrame *f) {
    return be32_of(f->data.bytes);
}
static size_t put_varint(uint8_t *p, uint32_t v) {
    size_t n = 0;

    while (v >= 0x80) {
        p[n++] = (uint8_t)(v | 0x80);
        v >>= 7;
    }
    p[n++] = (uint8_t)v;
    return n;
}
static void connect_vpw(void) {
    command(opendiag_Request_connect_tag);
    req.command.connect = (opendiag_Connect){.device = dev,
                                             .protocol = J2534_VPW,
                                             .baudrate = 10400,
                                             .connector = 1,
                                             .pins_count = 1,
                                             .pins = {2}};
    TEST_ASSERT_EQUAL_INT(0, call());
}
static uint32_t try_connect_can(void) {
    command(opendiag_Request_connect_tag);
    req.command.connect = (opendiag_Connect){.device = dev,
                                             .protocol = J2534_CAN,
                                             .baudrate = 500000,
                                             .connector = 1,
                                             .pins_count = 2,
                                             .pins = {6, 14}};
    return call();
}
static void clear_rx(uint32_t ch) {
    command(opendiag_Request_ioctl_tag);
    req.command.ioctl.target = ch;
    req.command.ioctl.id = BUS_IOCTL_CLEAR_RX_QUEUE;
    TEST_ASSERT_EQUAL_INT(0, call());
}

TEST(connect_reports_the_receive_ring_granted_to_each_channel_kind) {
    uint32_t can = connect_can(0);
    TEST_ASSERT_EQUAL_INT(J2534_RX_CAN_RING_BYTES, res.rx_queue_bytes);
    logical(can, false);
    TEST_ASSERT_EQUAL_INT(J2534_RX_RING_FLOOR_BYTES, res.rx_queue_bytes);
    connect_vpw();
    TEST_ASSERT_EQUAL_INT(J2534_RX_RING_FLOOR_BYTES, res.rx_queue_bytes);
}

TEST(a_short_heap_gives_a_can_channel_a_smaller_ring_and_says_so) {
    /* A heap that cannot give 32 KiB in one block steps down by halves. */
    idf_stub_heap_limit = J2534_RX_CAN_RING_BYTES - 1;
    connect_can(0);
    TEST_ASSERT_EQUAL_INT(J2534_RX_CAN_RING_BYTES / 2, res.rx_queue_bytes);
    TEST_ASSERT_TRUE(res.rx_queue_bytes >= J2534_RX_RING_FLOOR_BYTES);
}

TEST(
    a_logical_channel_the_heap_cannot_hold_is_refused_and_leaves_the_physical_one) {
    uint32_t can = connect_can(0);
    int held = idf_stub_heap_live;
    idf_stub_heap_limit = J2534_RX_RING_FLOOR_BYTES - 1;
    command(opendiag_Request_logical_connect_tag);
    opendiag_LogicalConnect *c = &req.command.logical_connect;
    c->physical = can;
    c->protocol = J2534_ISOTP;
    c->local_flags = 0;
    c->remote_flags = J2534_PAD;
    c->local_address.size = c->remote_address.size = 4;
    memcpy(c->local_address.bytes, "\0\0\x07\xe8\xf1", 5);
    memcpy(c->remote_address.bytes, "\0\0\x07\xe0\x10", 5);
    TEST_ASSERT_EQUAL_INT(J2534_LIMIT, call());
    /* Only the physical channel's ring is held; the refused one took nothing.
     */
    TEST_ASSERT_EQUAL_INT(held, idf_stub_heap_live);
    idf_stub_heap_limit = (size_t)-1;
    TEST_ASSERT_EQUAL_INT(0, call());
}

TEST(a_heap_that_cannot_give_the_floor_refuses_the_connect_and_claims_nothing) {
    idf_stub_heap_limit = J2534_RX_RING_FLOOR_BYTES - 1;
    TEST_ASSERT_EQUAL_INT(J2534_LIMIT, try_connect_can());
    TEST_ASSERT_FALSE(fake_can_is_up());
    TEST_ASSERT_EQUAL_INT(0, idf_stub_heap_live);
    /* The bus was never claimed, so a Connect with memory again goes through.
     */
    idf_stub_heap_limit = (size_t)-1;
    TEST_ASSERT_EQUAL_INT(0, try_connect_can());
    TEST_ASSERT_TRUE(fake_can_is_up());
}

TEST(disconnecting_a_channel_gives_its_ring_back) {
    uint32_t ch = connect_can(0);
    TEST_ASSERT_TRUE(idf_stub_heap_live >= 1);
    command(opendiag_Request_disconnect_tag);
    req.command.disconnect.id = ch;
    TEST_ASSERT_EQUAL_INT(0, call());
    TEST_ASSERT_EQUAL_INT(0, idf_stub_heap_live);
}

TEST(a_failed_bus_open_gives_the_ring_back) {
    fake_can_fail_setup(true);
    TEST_ASSERT_TRUE(try_connect_can() != 0);
    TEST_ASSERT_EQUAL_INT(0, idf_stub_heap_live);
}

TEST(the_rings_of_two_channels_are_separate_and_a_flood_marks_only_one) {
    uint32_t can = connect_can(0);
    filter(can, 1, 0, 0);
    uint32_t iso = logical(can, false);
    /* A VPW channel alongside, never fed. */
    connect_vpw();
    uint32_t vpw = res.id;

    receive_frames(0x100, J2534_RX_CAN_RING_BYTES / 40 + 20);
    /* The CAN ring overflowed; the others have no frames and no overflow. */
    TEST_ASSERT_EQUAL_INT(J2534_EMPTY, read_message(iso));
    TEST_ASSERT_EQUAL_INT(J2534_EMPTY, read_message(vpw));
    TEST_ASSERT_EQUAL_INT(0, read_message(can));
    TEST_ASSERT_EQUAL_INT(0x100, be32_of(res.message.data.bytes));
}

TEST(a_read_without_max_messages_is_answered_with_one_message) {
    uint32_t ch = connect_can(0);
    filter(ch, 1, 0, 0);
    const uint8_t data[8] = {3, 0x41, 0x0c, 0x55, 0, 0, 0, 0};
    fake_clock_advance_ms(5);
    fake_can_stage_stale(0x7e8, 8, data);
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(0, read_message(ch));
    uint32_t stamp = res.message.timestamp_us;
    TEST_ASSERT_TRUE(stamp != 0);

    /* The bytes sent for this frame before batching existed, built by hand:
     * count = 1, then the message: protocol, timestamp, extra_data_index and
     * data (the identifier, then the payload). */
    uint8_t golden[64], body[48];
    size_t body_len = 0, n = 0;
    body[body_len++] = 0x08;
    body[body_len++] = 0x05;
    body[body_len++] = 0x28;
    body_len += put_varint(body + body_len, stamp);
    body[body_len++] = 0x30;
    body[body_len++] = 12;
    body[body_len++] = 0x3a;
    body[body_len++] = 12;
    const uint8_t id_and_data[12] = {0,    0,    7, 0xe8, 3, 0x41,
                                     0x0c, 0x55, 0, 0,    0, 0};
    memcpy(body + body_len, id_and_data, 12);
    body_len += 12;
    golden[n++] = 0x18;
    golden[n++] = 1;
    golden[n++] = 0x22;
    golden[n++] = (uint8_t)body_len;
    memcpy(golden + n, body, body_len);
    n += body_len;

    /* The same frame again, asked for three ways that all mean "one message".
     */
    for (unsigned variant = 0; variant < 3; variant++) {
        fake_clock_reset();
        fake_clock_advance_ms(5);
        fake_can_stage_stale(0x7e8, 8, data);
        j2534_core_poll();
        command(opendiag_Request_read_tag);
        req.command.read.id = ch;
        if (variant == 1)
            req.command.read.max_messages = 0;
        if (variant == 2)
            req.command.read.max_messages = 1;
        TEST_ASSERT_EQUAL_INT(0, call());
        TEST_ASSERT_EQUAL_INT(n, reply_len);
        TEST_ASSERT_EQUAL_INT(0, memcmp(golden, reply, n));
        TEST_ASSERT_EQUAL_INT(0, res.batch_count);
    }
}

TEST(a_batched_read_returns_the_frames_already_received_in_order) {
    uint32_t ch = connect_can(0);
    filter(ch, 1, 0, 0);
    receive_frames(0x100, 5);

    TEST_ASSERT_EQUAL_INT(0, read_up_to(ch, 3));
    TEST_ASSERT_FALSE(res.has_message);
    TEST_ASSERT_EQUAL_INT(3, res.batch_count);
    TEST_ASSERT_EQUAL_INT(3, res.count);
    for (unsigned i = 0; i < 3; i++) {
        TEST_ASSERT_EQUAL_INT(0x100 + i, frame_id(&res.batch[i]));
        TEST_ASSERT_EQUAL_INT(12, res.batch[i].data.size);
        TEST_ASSERT_EQUAL_INT(i, res.batch[i].data.bytes[4]);
        TEST_ASSERT_FALSE(res.batch[i].indication);
        TEST_ASSERT_EQUAL_INT(0, res.batch[i].rx_status);
        TEST_ASSERT_TRUE(res.batch[i].timestamp_us != 0);
    }
    /* Fewer queued than asked for: what is there, no waiting to fill. */
    TEST_ASSERT_EQUAL_INT(0, read_up_to(ch, 32));
    TEST_ASSERT_EQUAL_INT(2, res.batch_count);
    TEST_ASSERT_EQUAL_INT(0x103, frame_id(&res.batch[0]));
    TEST_ASSERT_EQUAL_INT(0x104, frame_id(&res.batch[1]));
    TEST_ASSERT_EQUAL_INT(J2534_EMPTY, read_up_to(ch, 32));
}

TEST(a_batch_is_capped_at_the_device_limit) {
    uint32_t ch = connect_can(0);
    filter(ch, 1, 0, 0);
    receive_frames(0x100, J2534_READ_BATCH_MAX + 10);

    TEST_ASSERT_EQUAL_INT(0, read_up_to(ch, 1000));
    TEST_ASSERT_EQUAL_INT(J2534_READ_BATCH_MAX, res.batch_count);
    TEST_ASSERT_EQUAL_INT(0x100, frame_id(&res.batch[0]));
    TEST_ASSERT_EQUAL_INT(0, read_up_to(ch, 1000));
    TEST_ASSERT_EQUAL_INT(10, res.batch_count);
    TEST_ASSERT_EQUAL_INT(0x100 + J2534_READ_BATCH_MAX,
                          frame_id(&res.batch[0]));
}

TEST(a_batch_of_the_longest_frames_fits_one_wire_fragment) {
    uint32_t ch = connect_can(J2534_29BIT | J2534_CAN_BOTH);
    command(opendiag_Request_start_filter_tag);
    req.command.start_filter =
        (opendiag_Filter){.channel = ch, .type = 1, .flags = J2534_29BIT};
    req.command.start_filter.mask.size = req.command.start_filter.pattern.size =
        4;
    TEST_ASSERT_EQUAL_INT(0, call());
    /* Large timestamps, the longest identifiers and full payloads. */
    fake_clock_advance_ms(4000000);
    const uint8_t data[8] = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff};
    for (unsigned i = 0; i < J2534_READ_BATCH_MAX; i++)
        fake_can_stage_stale(0x80000000u | (0x1fffff00u + i), 8, data);
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(0, read_up_to(ch, J2534_READ_BATCH_MAX));
    TEST_ASSERT_EQUAL_INT(J2534_READ_BATCH_MAX, res.batch_count);
    TEST_ASSERT_EQUAL_INT(J2534_29BIT, res.batch[0].rx_status & J2534_29BIT);
    TEST_ASSERT_TRUE(reply_len <= J2534_FRAGMENT_MAX);
    /* The arithmetic the firmware asserts at build time: 27 bytes a frame. */
    TEST_ASSERT_TRUE(reply_len <= J2534_READ_BATCH_MAX * 27u + 32u);
}

TEST(the_overflow_mark_rides_on_the_frame_stored_after_the_loss) {
    uint32_t ch = connect_can(0);
    filter(ch, 1, 0, 0);
    receive_frames(0x100, 2);
    fake_can_stage_overflow();
    receive_frames(0x200, 3);

    /* The marked frame ends the batch and is its last entry; the two after it
     * stay in the ring for the next Read. */
    TEST_ASSERT_EQUAL_INT(0, read_up_to(ch, 10));
    TEST_ASSERT_EQUAL_INT(3, res.batch_count);
    for (unsigned i = 0; i < 3; i++)
        TEST_ASSERT_EQUAL_INT(i == 2 ? J2534_RX_OVERFLOW : 0,
                              res.batch[i].rx_status & J2534_RX_OVERFLOW);
    TEST_ASSERT_EQUAL_INT(0, read_up_to(ch, 10));
    TEST_ASSERT_EQUAL_INT(2, res.batch_count);
    for (unsigned i = 0; i < 2; i++)
        TEST_ASSERT_EQUAL_INT(0, res.batch[i].rx_status & J2534_RX_OVERFLOW);
}

TEST(a_marked_first_frame_is_a_batch_of_one) {
    uint32_t ch = connect_can(0);
    filter(ch, 1, 0, 0);
    fake_can_stage_overflow();
    receive_frames(0x200, 3);

    TEST_ASSERT_EQUAL_INT(0, read_up_to(ch, 10));
    TEST_ASSERT_EQUAL_INT(1, res.batch_count);
    TEST_ASSERT_EQUAL_INT(J2534_RX_OVERFLOW,
                          res.batch[0].rx_status & J2534_RX_OVERFLOW);
    TEST_ASSERT_EQUAL_INT(0, read_up_to(ch, 10));
    TEST_ASSERT_EQUAL_INT(2, res.batch_count);
}

TEST(a_ring_that_overflowed_reports_overflow_once_when_it_is_empty) {
    uint32_t ch = connect_can(0);
    filter(ch, 1, 0, 0);
    receive_frames(0x100, J2534_RX_CAN_RING_BYTES / 40 + 20);
    /* Read everything that was stored; the frames dropped after it left the
     * ring full of older ones and the mark is still set. */
    unsigned stored = 0;
    while (read_up_to(ch, 32) == 0)
        stored += res.batch_count;
    TEST_ASSERT_TRUE(stored >= J2534_RX_CAN_RING_BYTES / 40);
    /* The Read that found the ring empty answered the loss once: OVERFLOW, then
     * EMPTY. */
    TEST_ASSERT_EQUAL_INT(J2534_OVERFLOW, res.status);
    TEST_ASSERT_EQUAL_INT(J2534_EMPTY, read_up_to(ch, 32));
}

TEST(overflow_on_an_empty_ring_is_reported_once_to_a_batched_read) {
    uint32_t ch = connect_can(0);
    filter(ch, 1, 0, 0);
    /* A frame that no filter passes, flagged as following a loss, marks the
     * ring and stores nothing. */
    const uint8_t data[8] = {0};
    fake_can_stage_stale_status(0x100, 8, data, BUS_RX_BUFFER_OVERFLOW);
    clear_rx(ch);
    fake_can_stage_stale_status(0x100, 0, data, BUS_RX_BUFFER_OVERFLOW);
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(J2534_OVERFLOW, read_up_to(ch, 8));
    TEST_ASSERT_EQUAL_INT(J2534_EMPTY, read_up_to(ch, 8));
}

TEST(a_channel_that_cannot_batch_is_answered_with_the_single_message_form) {
    connect_vpw();
    uint32_t vpw = res.id;
    filter(vpw, 1, 0, 0);
    const uint8_t data[] = {0x48, 0x6b, 0x10, 0x41, 0x00, 0x00};
    fake_bus_stage_stale(FAKE_BUS_J1850_VPW, data, sizeof(data));
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(0, read_up_to(vpw, 8));
    TEST_ASSERT_TRUE(res.has_message);
    TEST_ASSERT_EQUAL_INT(0, res.batch_count);
    TEST_ASSERT_EQUAL_INT(1, res.count);
}

TEST(a_logical_channel_is_never_batched) {
    uint32_t iso = logical(connect_can(0), false);
    TEST_ASSERT_EQUAL_INT(J2534_EMPTY, read_up_to(iso, 8));
    TEST_ASSERT_EQUAL_INT(0, res.batch_count);
}

TEST(a_transmit_confirmation_ends_a_batch_and_comes_back_as_a_single_message) {
    uint32_t ch = connect_can(0);
    filter(ch, 1, 0, 0);
    receive_frames(0x100, 2);
    const uint8_t request[] = {0, 0, 0x07, 0xdf, 2, 1, 0, 0};
    queue(ch, J2534_CAN, 0, request, sizeof(request));
    TEST_ASSERT_EQUAL_INT(0, call());
    j2534_core_poll();
    receive_frames(0x300, 2);

    /* Two frames, then the confirmation that carries a handle: the batch
     * stops short of it, and it comes back whole in the single form. */
    TEST_ASSERT_EQUAL_INT(0, read_up_to(ch, 32));
    TEST_ASSERT_TRUE(res.batch_count >= 2);
    TEST_ASSERT_EQUAL_INT(0x100, frame_id(&res.batch[0]));
    bool saw_single = false;
    for (unsigned guard = 0; guard < 10 && !saw_single; guard++) {
        TEST_ASSERT_EQUAL_INT(0, read_up_to(ch, 32));
        saw_single = res.has_message && !res.batch_count;
    }
    TEST_ASSERT_TRUE(saw_single);
    TEST_ASSERT_EQUAL_INT(42, res.message.handle);
}

TEST(a_start_indication_with_no_data_travels_in_a_batch) {
    uint32_t ch = connect_can(0);
    filter(ch, 1, 0, 0);
    const uint8_t data[8] = {0};
    fake_can_stage_stale_status(0x100, 0, data, BUS_RX_START_OF_MSG);
    receive_frames(0x101, 1);
    TEST_ASSERT_EQUAL_INT(0, read_up_to(ch, 8));
    TEST_ASSERT_EQUAL_INT(2, res.batch_count);
    TEST_ASSERT_EQUAL_INT(J2534_START, res.batch[0].rx_status & J2534_START);
    TEST_ASSERT_EQUAL_INT(0, res.batch[0].data.size);
    TEST_ASSERT_FALSE(res.batch[0].indication);
}

TEST(a_held_batched_read_waits_for_one_frame_and_never_for_the_batch_to_fill) {
    uint32_t ch = connect_can(0);
    filter(ch, 1, 0, 0);
    command(opendiag_Request_read_tag);
    req.command.read =
        (opendiag_Read){.id = ch, .timeout_ms = 100, .max_messages = 8};
    TEST_ASSERT_TRUE(request_is_held());
    TEST_ASSERT_FALSE(poll_held());
    receive_frames(0x100, 1);
    /* One frame is queued, so the wait is over with that one frame. */
    TEST_ASSERT_TRUE(poll_held());
    TEST_ASSERT_EQUAL_INT(0, res.status);
    TEST_ASSERT_EQUAL_INT(1, res.batch_count);
}

TEST(a_held_batched_read_times_out_empty_like_any_other_read) {
    uint32_t ch = connect_can(0);
    filter(ch, 1, 0, 0);
    command(opendiag_Request_read_tag);
    req.command.read =
        (opendiag_Read){.id = ch, .timeout_ms = 20, .max_messages = 8};
    TEST_ASSERT_TRUE(request_is_held());
    fake_clock_advance_ms(25);
    TEST_ASSERT_TRUE(poll_held());
    TEST_ASSERT_EQUAL_INT(J2534_EMPTY, res.status);
}

TEST(the_ring_holds_800_frames_and_a_batched_read_returns_them_all_intact) {
    uint32_t ch = connect_can(0);
    filter(ch, 1, 0, 0);
    receive_frames(0x100, 800);

    unsigned seen = 0;
    while (read_up_to(ch, 32) == 0) {
        for (unsigned i = 0; i < res.batch_count; i++, seen++) {
            TEST_ASSERT_EQUAL_INT(0x100 + seen, frame_id(&res.batch[i]));
            TEST_ASSERT_EQUAL_INT((uint8_t)seen, res.batch[i].data.bytes[4]);
            TEST_ASSERT_EQUAL_INT(0,
                                  res.batch[i].rx_status & J2534_RX_OVERFLOW);
        }
    }
    TEST_ASSERT_EQUAL_INT(800, seen);
    TEST_ASSERT_EQUAL_INT(J2534_EMPTY, res.status);
}

TEST(clearing_the_receive_queue_empties_the_ring_for_a_batched_read) {
    uint32_t ch = connect_can(0);
    filter(ch, 1, 0, 0);
    receive_frames(0x100, 5);
    clear_rx(ch);
    TEST_ASSERT_EQUAL_INT(J2534_EMPTY, read_up_to(ch, 8));
}

TEST(a_batched_read_answers_over_the_wire_whatever_the_fragment_size) {
    uint32_t ch = connect_can(0);
    filter(ch, 1, 0, 0);
    receive_frames(0x100, J2534_READ_BATCH_MAX);
    command(opendiag_Request_read_tag);
    req.command.read.id = ch;
    req.command.read.max_messages = J2534_READ_BATCH_MAX;
    TEST_ASSERT_EQUAL_INT(0, wire_call());
    TEST_ASSERT_EQUAL_INT(J2534_READ_BATCH_MAX, res.batch_count);
    TEST_ASSERT_EQUAL_INT(0x100, frame_id(&res.batch[0]));
    TEST_ASSERT_EQUAL_INT(0x100 + J2534_READ_BATCH_MAX - 1,
                          frame_id(&res.batch[J2534_READ_BATCH_MAX - 1]));
}

static const char *printed_rx_stat(void) {
    static char text[2048];
    FILE *capture = tmpfile();

    TEST_ASSERT_NOT_NULL(capture);
    fflush(stdout);
    int saved = dup(STDOUT_FILENO);
    TEST_ASSERT_TRUE(saved >= 0);
    TEST_ASSERT_TRUE(dup2(fileno(capture), STDOUT_FILENO) >= 0);
    j2534_print_rx_stat();
    fflush(stdout);
    int restored = dup2(saved, STDOUT_FILENO);
    close(saved);
    rewind(capture);
    size_t length = fread(text, 1, sizeof(text) - 1, capture);
    text[length] = 0;
    fclose(capture);
    TEST_ASSERT_TRUE(restored >= 0);
    return text;
}

TEST(rxstat_reports_each_channels_granted_ring_and_counters) {
    TEST_ASSERT_NOT_NULL(strstr(printed_rx_stat(), "no J2534 channel open"));
    uint32_t ch = connect_can(0);
    filter(ch, 1, 0, 0);
    logical(ch, false);
    receive_frames(0x100, 10);
    const char *text = printed_rx_stat();
    char want[96];
    snprintf(want, sizeof(want), "ring: %u bytes granted",
             (unsigned)J2534_RX_CAN_RING_BYTES);
    TEST_ASSERT_NOT_NULL(strstr(text, "physical"));
    TEST_ASSERT_NOT_NULL(strstr(text, "logical"));
    TEST_ASSERT_NOT_NULL(strstr(text, want));
    TEST_ASSERT_NOT_NULL(strstr(text, "high water: 400 bytes, 10 messages"));
    TEST_ASSERT_NOT_NULL(strstr(text, "stored: 10, dropped (ring full): 0"));
}

/* The trace copies each line to the console while it is on. Turning it on
 * changes what is printed, never what the host gets back. */
TEST(the_j2534_trace_lines_follow_queued_sent_and_held_traffic) {
    char want[160];
    const char *text;
    uint32_t ch = connect_can(0);

    trace_set(TRACE_J2534, true);
    idf_stub_log_capture_start();
    queue(ch, J2534_CAN, 0, (const uint8_t *)"\0\0\x07\xdf\x01\x02", 6);
    TEST_ASSERT_EQUAL_INT(0, call());
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(0, read_message(ch));
    TEST_ASSERT_EQUAL_INT(J2534_TX_SUCCESS, res.message.rx_status);
    read_waiting(ch, 100);
    TEST_ASSERT_TRUE(request_is_held());
    fake_clock_advance_ms(100);
    TEST_ASSERT_TRUE(poll_held());
    TEST_ASSERT_EQUAL_INT(J2534_EMPTY, res.status);
    text = idf_stub_log_capture_stop();
    trace_set(TRACE_J2534, false);

    snprintf(want, sizeof(want),
             "I (J2534) queued: channel %lu, handle 42, protocol %lu, status "
             "0x00000000, 6 bytes: 00 00 07 df 01 02 \n",
             (unsigned long)ch, (unsigned long)J2534_CAN);
    TEST_ASSERT_NOT_NULL(strstr(text, want));
    snprintf(want, sizeof(want),
             "I (J2534) bus tx: channel %lu, handle 42, id 7df, 2 bytes: 01 02 "
             "\n",
             (unsigned long)ch);
    TEST_ASSERT_NOT_NULL(strstr(text, want));
    snprintf(want, sizeof(want),
             "I (J2534) transmit confirmed: channel %lu, handle 42, protocol "
             "%lu, status 0x00000008, 0 bytes: \n",
             (unsigned long)ch, (unsigned long)J2534_CAN);
    TEST_ASSERT_NOT_NULL(strstr(text, want));
    TEST_ASSERT_NOT_NULL(strstr(text, "request seq 0 op "));
    TEST_ASSERT_NOT_NULL(strstr(text, "held up to 100 ms\n"));
    TEST_ASSERT_NOT_NULL(strstr(text, "held request seq 0 timed out: status "));
}

TEST(the_j2534_trace_prints_nothing_while_it_is_off) {
    uint32_t ch = connect_can(0);

    idf_stub_log_capture_start();
    queue(ch, J2534_CAN, 0, (const uint8_t *)"\0\0\x07\xdf\x01\x02", 6);
    TEST_ASSERT_EQUAL_INT(0, call());
    j2534_core_poll();
    TEST_ASSERT_EQUAL_INT(0, read_message(ch));
    TEST_ASSERT_EQUAL_STRING("", idf_stub_log_capture_stop());
}

/* A frame the channel's filter drops is still in the bus record, with its
 * identifier printed at its own width: three digits, or eight when extended. */
TEST(bus_frames_are_traced_before_the_channel_filter_drops_them) {
    const uint8_t data[] = {3, 0x41, 0x0c, 0x55, 0, 0, 0, 0};
    const char *text;
    uint32_t p = connect_can(0);

    trace_set(TRACE_J2534, true);
    idf_stub_log_capture_start();
    fake_can_stage_stale(0x7e8, 8, data);
    fake_can_stage_stale(CAN_EFF_FLAG | 0x18daf110, 8, data);
    j2534_core_poll();
    text = idf_stub_log_capture_stop();
    trace_set(TRACE_J2534, false);

    TEST_ASSERT_NOT_NULL(strstr(text, "I (J2534) bus rx: channel "));
    TEST_ASSERT_NOT_NULL(
        strstr(text, "id 7e8, 8 bytes: 03 41 0c 55 00 00 00 00 \n"));
    TEST_ASSERT_NOT_NULL(
        strstr(text, "id 18daf110, 8 bytes: 03 41 0c 55 00 00 00 00 \n"));
    TEST_ASSERT_EQUAL_INT(J2534_EMPTY, read_message(p));
}

TEST(first_frame_and_its_flow_control_are_traced) {
    char want[160];
    const char *text;
    uint32_t ch = logical(connect_can(0), false);
    const uint8_t first[] = {0x10, 10, 1, 2, 3, 4, 5, 6};

    trace_set(TRACE_J2534, true);
    idf_stub_log_capture_start();
    fake_can_stage_stale(0x7e8, 8, first);
    j2534_core_poll();
    text = idf_stub_log_capture_stop();
    trace_set(TRACE_J2534, false);

    snprintf(want, sizeof(want),
             "I (J2534) first frame: channel %lu, handle 0, protocol %lu, "
             "status 0x00000002, 4 bytes: 00 00 07 e8 \n",
             (unsigned long)ch, (unsigned long)J2534_ISOTP);
    TEST_ASSERT_NOT_NULL(strstr(text, want));
    snprintf(want, sizeof(want),
             "I (J2534) bus tx: channel %lu, handle 0, id 7e0, ",
             (unsigned long)ch);
    TEST_ASSERT_NOT_NULL(strstr(text, want));
    TEST_ASSERT_NOT_NULL(strstr(text, "bytes: 30 "));
}

static unsigned count_of(const char *text, const char *what) {
    unsigned count = 0;

    while ((text = strstr(text, what))) {
        text += strlen(what);
        count++;
    }
    return count;
}

/* Every CAN frame an ISO-TP message becomes carries the message's handle: the
 * first frame, and the consecutive frames sent together as one train. */
TEST(each_frame_of_a_segmented_message_is_traced_with_its_handle) {
    char want[96];
    const char *text;
    uint32_t ch;

    trace_set(TRACE_J2534, true);
    idf_stub_log_capture_start();
    ch = queue_segmented();
    stage_flow_control(0, 0);
    j2534_core_poll();
    text = idf_stub_log_capture_stop();
    trace_set(TRACE_J2534, false);

    TEST_ASSERT_EQUAL_INT(6, fake_can_sent_count());
    snprintf(want, sizeof(want),
             "I (J2534) bus tx: channel %lu, handle 42, id 7e0, 8 bytes: ",
             (unsigned long)ch);
    TEST_ASSERT_EQUAL_INT(6, count_of(text, want));
    TEST_ASSERT_EQUAL_INT(6, count_of(text, "bus tx"));
}

TEST(a_failed_isotp_frame_is_traced_with_its_handle) {
    const uint8_t msg[] = {0, 0, 7, 0xe0, 0x09, 0x02};
    char want[96];
    const char *text;
    uint32_t ch = logical(connect_can(0), false);

    queue(ch, J2534_ISOTP, J2534_PAD, msg, sizeof(msg));
    TEST_ASSERT_EQUAL_INT(0, call());
    trace_set(TRACE_J2534, true);
    idf_stub_log_capture_start();
    fake_can_fail_next_send();
    j2534_core_poll();
    text = idf_stub_log_capture_stop();
    trace_set(TRACE_J2534, false);

    snprintf(want, sizeof(want),
             "I (J2534) bus tx failed: channel %lu, handle 42, id 7e0, status ",
             (unsigned long)ch);
    TEST_ASSERT_NOT_NULL(strstr(text, want));
}

/* Clearing the queue lets the host queue again while the old frame is still in
 * the driver. The old frame's line keeps the handle it was sent under. */
TEST(a_cleared_frame_is_not_traced_with_the_next_messages_handle) {
    char want[96];
    const char *text;
    uint32_t ch = connect_can(0);

    fake_bus_tx_hold(true);
    queue(ch, J2534_CAN, 0, (const uint8_t *)"\0\0\x07\xdf", 4);
    TEST_ASSERT_EQUAL_INT(0, call());
    j2534_core_poll();
    command(opendiag_Request_ioctl_tag);
    req.command.ioctl =
        (opendiag_Ioctl){.target = ch, .id = BUS_IOCTL_CLEAR_TX_QUEUE};
    TEST_ASSERT_EQUAL_INT(0, call());
    queue(ch, J2534_CAN, 0, (const uint8_t *)"\0\0\x07\xe0", 4);
    req.command.queue.message.handle = 43;
    TEST_ASSERT_EQUAL_INT(0, call());

    trace_set(TRACE_J2534, true);
    idf_stub_log_capture_start();
    fake_bus_tx_hold(false);
    j2534_core_poll();
    j2534_core_poll();
    text = idf_stub_log_capture_stop();
    trace_set(TRACE_J2534, false);

    snprintf(want, sizeof(want),
             "I (J2534) bus tx failed: channel %lu, handle 42, id 7df, status ",
             (unsigned long)ch);
    TEST_ASSERT_NOT_NULL(strstr(text, want));
    snprintf(want, sizeof(want),
             "I (J2534) bus tx: channel %lu, handle 43, id 7e0, ",
             (unsigned long)ch);
    TEST_ASSERT_NOT_NULL(strstr(text, want));
}

/* A frame that did not go out has no echo, so its failure line is the only
 * record, with the status the bus gave. */
TEST(failed_send_is_traced_with_its_status) {
    char want[160];
    const char *text;
    uint32_t ch = connect_can(0);

    queue(ch, J2534_CAN, 0, (const uint8_t *)"\0\0\x07\xdf", 4);
    TEST_ASSERT_EQUAL_INT(0, call());
    trace_set(TRACE_J2534, true);
    idf_stub_log_capture_start();
    fake_can_fail_next_send();
    j2534_core_poll();
    text = idf_stub_log_capture_stop();
    trace_set(TRACE_J2534, false);

    snprintf(want, sizeof(want),
             "I (J2534) bus tx failed: channel %lu, handle 42, id 7df, status ",
             (unsigned long)ch);
    TEST_ASSERT_NOT_NULL(strstr(text, want));
    snprintf(want, sizeof(want),
             "I (J2534) transmit failed: channel %lu, handle 42, protocol %lu, "
             "status 0x00000200, 0 bytes: \n",
             (unsigned long)ch, (unsigned long)J2534_CAN);
    TEST_ASSERT_NOT_NULL(strstr(text, want));
}

/* The wire sequence the host sent is on the core's lines, so the console can be
 * matched to the driver's log. */
TEST(trace_lines_carry_the_wire_sequence_of_the_request) {
    const char *text;

    trace_set(TRACE_J2534, true);
    idf_stub_log_capture_start();
    command(opendiag_Request_capabilities_tag);
    TEST_ASSERT_EQUAL_INT(0, wire_call());
    text = idf_stub_log_capture_stop();
    trace_set(TRACE_J2534, false);

    TEST_ASSERT_NOT_NULL(strstr(text, "I (J2534) request seq 77 op "));
}
