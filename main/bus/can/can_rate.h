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
 * 95.2k is not in the list. The driver can calculate a timing for it on the
 * ESP32-S3, which is why it is not written off as impossible. The calculation
 * (ESP-IDF v6.1.1, twai_node_timing_calc_param() in esp_twai.c, with the S3
 * limits from esp_hal_twai/esp32s3/include/hal/twai_ll.h): the APB clock is
 * 80 MHz, so a bit is 80000000 / 95238 = 840 time quanta. The smallest BRP
 * that splits 840 into 3 to 25 quanta is 35, giving 24 quanta, with TSEG1 16
 * (capped, since 750 permille wants 17) and TSEG2 7. The real rate is 95238
 * bit/s and the sample point 70.8%, not the 75% asked for. That is a
 * calculation, not a measurement: it has not been run on a chip or a bus, and
 * it assumes the APB clock stays at 80 MHz (CONFIG_PM_ENABLE off, CPU 240 MHz).
 * Listing 95.2k here would let a 95 kbit/s request run on the nearby rate
 * above, so it stays out until a bench capture shows that timing works.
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
