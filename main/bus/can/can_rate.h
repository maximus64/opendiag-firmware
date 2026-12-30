/* SPDX-License-Identifier: GPL-3.0-only */
#pragma once

#include <stdbool.h>
#include <stdint.h>

/**
 * @brief The bit rate the adapter runs for @p rate, or 0 if it offers none.
 *
 * One list for every front-end: the driver, J2534 and SLCAN all call this, so
 * they cannot disagree. A request within 0.5% of an entry gets that entry. That
 * is what lets 500 kbit/s divided by a whole number (83.3k, 33.3k), or the
 * SJA1000 register pair SLCAN's 's' carries, land on a rate the adapter
 * offers. Anything else is refused rather than run at a nearby speed on a live
 * bus.
 *
 * Beyond the OBD-II rates: 10k and 20k (older body buses), 33.3k, 83.3k and
 * 95.2k (comfort and medium speed buses on some makes), 100k and 800k.
 */
static inline uint32_t can_bitrate_canonical(uint32_t rate) {
    static const uint32_t rates[] = {10000,  20000,  33333,  50000,
                                     83333,  95238,  100000, 125000,
                                     250000, 500000, 800000, 1000000};

    for (unsigned i = 0; i < sizeof(rates) / sizeof(rates[0]); i++) {
        if ((uint64_t)rate * 1000 >= (uint64_t)rates[i] * 995 &&
            (uint64_t)rate * 1000 <= (uint64_t)rates[i] * 1005)
            return rates[i];
    }
    return 0;
}
