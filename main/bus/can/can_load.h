/* SPDX-License-Identifier: GPL-3.0-only */
#pragma once

#include <stdint.h>

#include "can_frame.h"

/**
 * @file can_load.h
 * @brief The arithmetic behind the shell's `can load` traffic generator.
 *
 * Bus load is the share of time the wire is busy, and that depends on the
 * frames' stuffed length, not on how many there are: an 8 byte frame is 111
 * bits with nothing to stuff and over 130 with a payload full of runs. So the
 * generator paces by the bits each frame really costs, and a "60%" run keeps
 * the bus busy 60% of the time whatever the counter in the payload happens
 * to be. Kept free of RTOS and driver calls so the host tests can check it.
 */

/** Bytes 0-3 of a generated frame: the counter, big-endian. */
#define CAN_LOAD_COUNTER_BYTES 4u

/**
 * @brief Bits a classic data or remote frame occupies on the wire.
 *
 * SOF through the CRC with stuff bits inserted as ISO 11898-1 does it (a stuff
 * bit counts towards the next run), then the CRC delimiter, the ACK slot and
 * delimiter, EOF, and the three bit intermission that has to pass before the
 * next frame can start. @p f->id carries CAN_EFF_FLAG and CAN_RTR_FLAG.
 */
unsigned can_frame_wire_bits(const struct can_frame *f);

/**
 * @brief When a frame should be released, counted from the start of a run.
 *
 * @param bits_before Wire bits of every frame released before it.
 * @param bitrate     Bus bit rate.
 * @param percent     Target load, 1 to 100.
 * @return Microseconds after the run started.
 */
uint64_t can_load_due_us(uint64_t bits_before, uint32_t bitrate,
                         unsigned percent);

/** @brief Load actually achieved, in tenths of a percent. 0 if @p us is 0. */
unsigned can_load_permille(uint64_t bits, uint64_t us, uint32_t bitrate);

/**
 * @brief Fill a generated frame's payload.
 *
 * The counter big-endian in bytes 0-3 and its bitwise complement in 4-7. A
 * receiver finds a lost frame as a gap in the counter, and a frame whose two
 * halves disagree as corrupt rather than lost.
 */
void can_load_payload(uint32_t counter, uint8_t data[8]);
