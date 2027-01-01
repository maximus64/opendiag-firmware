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
 * Beyond the OBD-II rates: 10k and 20k (older body buses), 33.3k, 83.3k
 * (comfort and medium speed buses on some makes), 100k and 800k.
 *
 * 95.2k is not in the list. The ESP-IDF calculation (v6.1.1,
 * twai_node_timing_calc_param() in esp_twai.c, with the S3 limits from
 * esp_hal_twai/esp32s3/include/hal/twai_ll.h) does not give a usable timing
 * for it. The APB clock is 80 MHz, so a bit is 80000000 / 95238 = 840 time
 * quanta. The calculation takes the smallest BRP that splits 840 into at most
 * 25 quanta (TSEG1 16 + TSEG2 8 + 1, and the S3 has no propagation segment),
 * which is 35. The S3 HAL refuses an odd BRP (twai_ll_check_brp_validation()),
 * so node creation fails. BRP 42 with 20 quanta, TSEG1 14 and TSEG2 5 gives
 * the same rate with a 75% sample point (15 / 20), but it is a hand-set
 * timing, not one the calculation returns. That is a calculation, not a
 * measurement: it has not been run on a chip or a bus, and it assumes the APB
 * clock stays at 80 MHz (CONFIG_PM_ENABLE off, CPU 240 MHz). Listing 95.2k
 * here would let a 95 kbit/s request run on the nearby rate above, so it stays
 * out until a bench capture shows that timing works.
 */
static inline uint32_t can_bitrate_canonical(uint32_t rate) {
    static const uint32_t rates[] = {10000,  20000,  33333,  50000,
                                     83333,  100000, 125000, 250000,
                                     500000, 800000, 1000000};

    for (unsigned i = 0; i < sizeof(rates) / sizeof(rates[0]); i++) {
        if ((uint64_t)rate * 1000 >= (uint64_t)rates[i] * 995 &&
            (uint64_t)rate * 1000 <= (uint64_t)rates[i] * 1005)
            return rates[i];
    }
    return 0;
}
