/* SPDX-License-Identifier: GPL-3.0-only */
/**
 * @file fake_can_bus.h
 * @brief Test double for main/bus/can/can_bus.c.
 *
 * Two ways to stage a received frame, because the ELM327 layer drains the
 * receive queue before every transmit:
 *
 *   fake_can_stage_response() - delivered only after the next can_send(), the
 *                               way an ECU answers a request.
 *   fake_can_stage_stale()    - available immediately, so a test can prove the
 *                               pre-send drain really discards it.
 *
 * Each staged frame carries a delivery delay in milliseconds that is charged
 * to the fake clock when the frame is handed over. That is how a test makes a
 * reply arrive after the AT ST timeout, or inside an extended response-pending
 * window.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "can_bus.h"

void fake_can_reset(void);

/* --- Staging received traffic --- */

/** Queue a frame the ECU sends @p delay_ms after the next request goes out. */
void fake_can_stage_response(uint32_t id, uint8_t dlc, const uint8_t *data,
                             uint32_t delay_ms);

/**
 * @brief Queue a frame released only after @p after_sends further transmits.
 *
 * Use 2 for the consecutive frames of a multi-frame reply, which a real ECU
 * only sends once it has seen the flow control frame.
 */
void fake_can_stage_response_at(uint32_t id, uint8_t dlc, const uint8_t *data,
                                uint32_t delay_ms, int after_sends);

/** Queue a frame that is already sitting in the driver before any request. */
void fake_can_stage_stale(uint32_t id, uint8_t dlc, const uint8_t *data);

/** As fake_can_stage_stale(), with BUS_RX_* flags on the received message. */
void fake_can_stage_stale_status(uint32_t id, uint8_t dlc, const uint8_t *data,
                                 uint32_t status);

/** The next frame reports BUS_RX_BUFFER_OVERFLOW, as after a lost burst. */
void fake_can_stage_overflow(void);

/**
 * @brief Errors already on the driver's count, as an earlier session leaves
 *        them. The next open clears them, as can_setup() does.
 */
void fake_can_stage_bus_errors(uint32_t errors);

/* --- Inspecting the driver's lifecycle --- */

int fake_can_setup_count(void);
int fake_can_teardown_count(void);

/** Baud rate of the most recent can_bus_setup(), or -1 if never set up. */
int fake_can_last_baud(void);

bool fake_can_is_up(void);

/** Whether the most recent open asked for listen-only. */
bool fake_can_last_listen_only(void);

/** Makes the next can_send() fail, to exercise the error path. */
void fake_can_fail_next_send(void);

/** Lets @p sends more can_send() calls succeed, then fails the one after. */
void fake_can_fail_send_after(int sends);
/** Reports each controlled send as having ended @p lag_us before it returns,
 * as the hardware finishes before the task that collects it hears. */
void fake_can_tx_end_lag_us(uint32_t lag_us);

/** Makes can_bus_setup() refuse, to exercise a driver that will not start. */
void fake_can_fail_setup(bool fail);

/** Makes the next @p count can_bus_setup() calls fail, then setup succeeds
 * again. */
void fake_can_fail_next_setups(int count);

/** Called inside setup/teardown to exercise a reserved, inactive CAN claim. */
void fake_can_on_lifecycle(void (*hook)(void));

/* --- Inspecting transmitted traffic --- */

int fake_can_sent_count(void);

/** Frame at @p idx of the transmit log, or NULL. */
const struct can_frame *fake_can_sent(int idx);

void fake_can_fail_confirmed_send(void);
void fake_can_abort_confirmed_send(void);

/* --- The signal on pins 6 and 14 (ELM327 search, ELM327DSL p.65) --- */

/**
 * @brief Put a signal on the bus: valid frames at @p bitrate, and errors at any
 *        other rate.
 *
 * Each open at @p bitrate receives @p frames frames at once. Each open at any
 * other rate counts @p errors bus errors. A @p bitrate of zero is a quiet bus,
 * which is the default after fake_can_reset().
 */
void fake_can_set_signal(uint32_t bitrate, int frames, uint32_t errors);

/**
 * @brief Override what open number @p idx sees, instead of the signal.
 *
 * Lets a test make one listening window disagree with the others, which is what
 * a transient looks like. Counted from the first open after fake_can_reset().
 */
void fake_can_script_open(int idx, uint32_t bitrate, int frames,
                          uint32_t errors);

/** How many times the driver has been opened, listen-only or not. */
int fake_can_open_count(void);

/** Bit rate of open number @p idx, or 0 when there was no such open. */
uint32_t fake_can_open_bitrate(int idx);

/** Whether open number @p idx asked for listen-only. */
bool fake_can_open_listen(int idx);
