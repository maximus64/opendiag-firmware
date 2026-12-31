/* SPDX-License-Identifier: GPL-3.0-only */
/**
 * @file elm327_can_signal.c
 * @brief The send rule of ELM327DSL p.65, as a function of the classified
 * signal.
 */

#include "elm327_can_signal.h"

#define RATE_500K 500000u
#define RATE_250K 250000u

/*
 * The datasheet's gates (p.65), with the bits from p.76:
 *
 *   quiet         allowed when PP 28 b0 is set
 *   signal 500k   allowed when the setting is 500k, or PP 28 b7 is clear
 *   signal 250k   allowed when the setting is 250k, or PP 28 b6 is clear
 *   other rate    allowed only when the setting is not 250k or 500k
 *
 * So a standard rate that does not match the setting is refused, unless its
 * match bit has been cleared. A non-standard rate is refused for a standard
 * setting, because the bit-level frames would be errors there.
 */
bool elm327_can_signal_send_ok(elm327_can_signal_t signal, uint32_t bitrate,
                               uint8_t pp28) {
    bool standard_setting = bitrate == RATE_500K || bitrate == RATE_250K;

    switch (signal) {
    case ELM327_CAN_SIGNAL_QUIET:
        return (pp28 & ELM327_PP28_SEND_IF_QUIET) != 0;
    case ELM327_CAN_SIGNAL_500K:
        return bitrate == RATE_500K || (pp28 & ELM327_PP28_500K_MATCH) == 0;
    case ELM327_CAN_SIGNAL_250K:
        return bitrate == RATE_250K || (pp28 & ELM327_PP28_250K_MATCH) == 0;
    case ELM327_CAN_SIGNAL_OTHER:
        return !standard_setting;
    }

    return false;
}
