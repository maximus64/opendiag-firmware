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
 *      link task from the interrupt queue. A CAN channel asks for the large
 *      ring and steps down to the floor when memory is short. Every other
 *      channel kind takes the floor size.
 *   3. The batch cap: how many frames one `Read` may return.
 *
 * To hold more, change the values below (Kconfig: menuconfig, OpenDIAG CAN
 * receive buffering, or `sdkconfig.defaults`); nothing else in the code
 * assumes a size. docs/j2534.md (Receive buffering) says what to check when
 * raising them.
 *
 * The defaults here apply when the build does not define the option, as in
 * the host tests. Keep them equal to the defaults in `Kconfig.projbuild`.
 */

#pragma once

#include <stddef.h>

#ifndef CONFIG_OPENDIAG_CAN_RX_QUEUE_LEN
#define CONFIG_OPENDIAG_CAN_RX_QUEUE_LEN 256
#endif
#ifndef CONFIG_OPENDIAG_J2534_CAN_RX_RING_LOG2
#define CONFIG_OPENDIAG_J2534_CAN_RX_RING_LOG2 15
#endif
#ifndef CONFIG_OPENDIAG_J2534_RX_RING_FLOOR_LOG2
#define CONFIG_OPENDIAG_J2534_RX_RING_FLOOR_LOG2 13
#endif
#ifndef CONFIG_OPENDIAG_J2534_READ_BATCH_MAX
#define CONFIG_OPENDIAG_J2534_READ_BATCH_MAX 32
#endif
#ifndef CONFIG_OPENDIAG_J2534_RX_HEAP_MARGIN
#define CONFIG_OPENDIAG_J2534_RX_HEAP_MARGIN 8192
#endif

/** Frames the interrupt queue holds behind the one in the controller. */
#define CAN_RX_QUEUE_LEN ((unsigned)CONFIG_OPENDIAG_CAN_RX_QUEUE_LEN)

/**
 * Ring sizes are powers of two, so a position wraps with a mask, and so a
 * request can be halved until it fits.
 */
#define J2534_RX_RING_LOG2_MAX 24u

/** Ring a CAN channel asks for first, in bytes. */
#define J2534_RX_CAN_RING_BYTES                                                \
    ((size_t)1 << CONFIG_OPENDIAG_J2534_CAN_RX_RING_LOG2)

/**
 * Smallest ring any channel is given, in bytes. A request that cannot be
 * given this much fails; anything between this and the ask is granted by
 * halving, and reported to the host.
 */
#define J2534_RX_RING_FLOOR_BYTES                                              \
    ((size_t)1 << CONFIG_OPENDIAG_J2534_RX_RING_FLOOR_LOG2)

/**
 * Heap kept free beyond what the logical channels need, for the BLE stack's
 * runtime allocations and fragmentation. The reserve itself is derived in
 * `j2534.c`, where the buffer sizes are known.
 */
#define J2534_RX_HEAP_MARGIN_BYTES ((size_t)CONFIG_OPENDIAG_J2534_RX_HEAP_MARGIN)

/** Most frames one Read may return. Bounded by the protobuf `Response.batch`.
 */
#define J2534_READ_BATCH_MAX ((unsigned)CONFIG_OPENDIAG_J2534_READ_BATCH_MAX)

_Static_assert(CONFIG_OPENDIAG_J2534_RX_RING_FLOOR_LOG2 >= 8 &&
                   CONFIG_OPENDIAG_J2534_CAN_RX_RING_LOG2 <=
                       (int)J2534_RX_RING_LOG2_MAX,
               "ring sizes are 2^8 to 2^24 bytes");
_Static_assert(CONFIG_OPENDIAG_J2534_RX_RING_FLOOR_LOG2 <=
                   CONFIG_OPENDIAG_J2534_CAN_RX_RING_LOG2,
               "the floor cannot exceed the first ask");
_Static_assert(CONFIG_OPENDIAG_CAN_RX_QUEUE_LEN >= 2,
               "the interrupt queue holds at least two frames");
_Static_assert(CONFIG_OPENDIAG_J2534_READ_BATCH_MAX >= 1,
               "a Read returns at least one frame");
