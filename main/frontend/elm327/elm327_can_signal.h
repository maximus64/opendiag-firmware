/* SPDX-License-Identifier: GPL-3.0-only */
/**
 * @file elm327_can_signal.h
 * @brief Whether a CAN send may go out while the ELM327 front-end searches.
 *
 * ELM327DSL v2.3 p.65 ("CAN Input Frequency Matching") and p.76 (PP 28). The
 * ELM327 measures the signal on pins 6 and 14 before a search sends anything,
 * because a bus at the wrong rate breaks every frame sent onto it. The rule
 * below is the datasheet's send logic, with the signal already classified.
 *
 * The datasheet takes one measurement and sends on it (p.65: "a send is allowed
 * if the input signal frequency matches the CAN setting ... or if there appears
 * to be no signal"). There is no second look in the datasheet, so none is added
 * to the rule here. The listen window that produces the measurement is not
 * given there, and it is the front-end's own choice; see elm327_at.c.
 *
 * Classifying the signal is the caller's job, and it is done on the bus. This
 * file only decides, so the table can be tested without hardware.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

/** What the bus on pins 6 and 14 carries, as the search sees it. */
typedef enum {
    /** No frames and no errors: nothing is on the wires. */
    ELM327_CAN_SIGNAL_QUIET,
    /** Valid frames at 500 kbit/s. */
    ELM327_CAN_SIGNAL_500K,
    /** Valid frames at 250 kbit/s. */
    ELM327_CAN_SIGNAL_250K,
    /** Errors and no valid frame at either standard rate: another rate. */
    ELM327_CAN_SIGNAL_OTHER,
} elm327_can_signal_t;

/** PP 28 bits, p.76. A set bit makes its match required; zero ignores it. */
#define ELM327_PP28_500K_MATCH (1u << 7)
#define ELM327_PP28_250K_MATCH (1u << 6)
/** Set: a send is allowed when the bus is quiet. The datasheet default. */
#define ELM327_PP28_SEND_IF_QUIET (1u << 0)

/**
 * @brief Whether a send at @p bitrate may go out, given what the bus carries.
 *
 * @param bitrate The CAN rate the protocol would open the bus at, in bit/s.
 * @param pp28    The active PP 28 value.
 */
bool elm327_can_signal_send_ok(elm327_can_signal_t signal, uint32_t bitrate,
                               uint8_t pp28);
