/* SPDX-License-Identifier: GPL-3.0-only */
/**
 * @file elm327_pp.h
 * @brief The ELM327 programmable parameters this firmware keeps: PP 28 only.
 *
 * ELM327DSL v2.3 p.71 describes the mechanism. A parameter is written in two
 * steps, the value first and then ON, and it takes effect only when the
 * defaults are next restored (AT D, AT Z, AT WS, or power on), as p.72 marks
 * its "D" type. Values survive power off, so the stored copy lives in NVS.
 */

#pragma once

#include <stdint.h>

/**
 * PP 28, CAN filter settings for sends while searching (p.76). p.65: "All bits
 * of PP 28 are set to 1 by default (requiring frequency matching, unless no
 * signal is detected), but may be changed at any time." Clearing a bit is how a
 * user opts out of the check, and it is a choice the datasheet leaves to them.
 */
#define ELM327_PP28_DEFAULT 0xFF

/**
 * @brief Read the stored parameters back and make them the active ones.
 *
 * Called when the front-end starts, which is power on as far as the parameters
 * are concerned. Safe to call again.
 */
void elm327_pp_load(void);

/**
 * @brief Make the stored values active: the defaults-restored step of p.71.
 *
 * AT D, AT Z and AT WS call this, through the ELM327 defaults.
 */
void elm327_pp_restore_defaults(void);

/** The PP 28 value in force now. */
uint8_t elm327_pp28_active(void);

/**
 * @brief Run one AT PP argument, the text after "PP".
 *
 * Accepted: 28SVhh (set the pending value), 28ON and 28OFF (make it effective
 * or disable it), and FFOFF (every parameter back to its default). Only PP 28
 * exists here; any other number is refused, as is a value that is not two hex
 * digits.
 *
 * @return 0 on success, negative when the argument was refused or the value
 *         could not be stored. The active value is unchanged on failure.
 */
int elm327_pp_command(const char *arg);
