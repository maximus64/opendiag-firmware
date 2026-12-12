/* SPDX-License-Identifier: GPL-3.0-only */
/**
 * @file rx_config.h
 * @brief Every size that decides how many received CAN frames the adapter
 *        holds, in one place.
 *
 * Three buffers sit between the bus and the host, and each is sized here:
 *
 *   1. The interrupt queue (`can_bus.c`): the driver's receive interrupt
 *      puts each frame in it. Internal RAM only, because the interrupt writes
 *      it. One per controller, and there is one TWAI controller (the auxiliary
 *      port is the same controller on other pins), so one queue is the right
 *      number.
 *   2. The J2534 receive ring (`j2534_rx.c`): one per channel, filled by the
 *      link task from the interrupt queue. A CAN channel asks for 32 KiB and
 *      steps down by halves to the floor if the heap cannot give it. Every
 *      other channel kind takes the floor size.
 *   3. The batch cap: how many frames one `Read` may return.
 *
 * Only the interrupt queue length and the floor are configurable (Kconfig:
 * menuconfig, OpenDIAG CAN receive buffering, or `sdkconfig.defaults`). The
 * CAN ring and the batch cap are fixed: docs/j2534.md (Receive buffering)
 * gives the sizing.
 *
 * The defaults here apply when the build does not define the option, as in
 * the host tests. Keep them equal to the defaults in `Kconfig.projbuild`.
 */

#pragma once

#include <stddef.h>

#ifndef CONFIG_OPENDIAG_CAN_RX_QUEUE_LEN
#define CONFIG_OPENDIAG_CAN_RX_QUEUE_LEN 256
#endif
#ifndef CONFIG_OPENDIAG_J2534_RX_RING_FLOOR_LOG2
#define CONFIG_OPENDIAG_J2534_RX_RING_FLOOR_LOG2 13
#endif

/** Frames the interrupt queue holds behind the one in the controller. */
#define CAN_RX_QUEUE_LEN ((unsigned)CONFIG_OPENDIAG_CAN_RX_QUEUE_LEN)

/**
 * Ring sizes are powers of two, so a position wraps with a mask, and so a
 * request can be halved until it fits.
 */
#define J2534_RX_RING_LOG2_MAX 24u

/** Ring a CAN channel asks for first, in bytes: 32 KiB, 819 frames of the
 *  longest kind at 40 bytes each. */
#define J2534_RX_CAN_RING_LOG2 15
#define J2534_RX_CAN_RING_BYTES ((size_t)1 << J2534_RX_CAN_RING_LOG2)

/**
 * Smallest ring any channel is given, in bytes. A request that cannot be
 * given this much fails; anything between this and the ask is granted by
 * halving, and reported to the host.
 */
#define J2534_RX_RING_FLOOR_BYTES                                              \
    ((size_t)1 << CONFIG_OPENDIAG_J2534_RX_RING_FLOOR_LOG2)

/**
 * Most frames one Read may return. A frame of the longest kind encodes to 27
 * bytes and the rest of the reply takes 32, so 32 frames are 896 bytes; the
 * build asserts (`j2534.c`) that a full batch fits one wire fragment. The
 * protobuf `Response.batch` array holds 64.
 */
#define J2534_READ_BATCH_MAX 32u

_Static_assert(CONFIG_OPENDIAG_J2534_RX_RING_FLOOR_LOG2 >= 13 &&
                   CONFIG_OPENDIAG_J2534_RX_RING_FLOOR_LOG2 <=
                       (int)J2534_RX_RING_LOG2_MAX,
               "the floor is 2^13 to 2^24 bytes");
_Static_assert(CONFIG_OPENDIAG_J2534_RX_RING_FLOOR_LOG2 <=
                   J2534_RX_CAN_RING_LOG2,
               "the floor cannot exceed the CAN ring");
_Static_assert(CONFIG_OPENDIAG_CAN_RX_QUEUE_LEN >= 2,
               "the interrupt queue holds at least two frames");
