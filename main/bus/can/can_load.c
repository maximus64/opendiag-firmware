/* SPDX-License-Identifier: GPL-3.0-only */
#include "can_load.h"

#include <stdbool.h>

/* SOF, 29 bit id with SRR and IDE, RTR, r1, r0, DLC, 64 data bits, CRC. */
#define STUFFED_MAX_BITS 118u

/* CRC delimiter, ACK slot, ACK delimiter, seven EOF bits, intermission. */
#define FIXED_TAIL_BITS 13u

typedef struct {
    uint8_t bit[STUFFED_MAX_BITS];
    unsigned n;
} bit_string_t;

static void put(bit_string_t *s, uint32_t value, unsigned width) {
    while (width--)
        s->bit[s->n++] = (uint8_t)((value >> width) & 1u);
}

/* ISO 11898-1 CRC-15, polynomial 0x4599, over SOF to the end of the data. */
static uint16_t crc15(const bit_string_t *s) {
    uint16_t crc = 0;

    for (unsigned i = 0; i < s->n; i++) {
        bool next = s->bit[i] ^ ((crc >> 14) & 1u);

        crc = (uint16_t)((crc << 1) & 0x7fffu);
        if (next)
            crc ^= 0x4599u;
    }
    return crc;
}

unsigned can_frame_wire_bits(const struct can_frame *f) {
    bit_string_t s = {.n = 0};
    bool extended = (f->id & CAN_EFF_FLAG) != 0;
    bool remote = (f->id & CAN_RTR_FLAG) != 0;
    unsigned dlc = f->dlc > 15 ? 15 : f->dlc;
    unsigned bytes = remote ? 0 : (dlc > 8 ? 8 : dlc);
    unsigned stuffed, run = 0;
    uint8_t last = 2;

    put(&s, 0, 1); /* SOF */
    if (extended) {
        uint32_t id = f->id & CAN_EFF_MASK;

        put(&s, id >> 18, 11);
        put(&s, 1, 1); /* SRR */
        put(&s, 1, 1); /* IDE */
        put(&s, id, 18);
        put(&s, remote, 1);
        put(&s, 0, 2); /* r1, r0 */
    } else {
        put(&s, f->id & CAN_SFF_MASK, 11);
        put(&s, remote, 1);
        put(&s, 0, 2); /* IDE, r0 */
    }
    put(&s, dlc, 4);
    for (unsigned i = 0; i < bytes; i++)
        put(&s, f->data[i], 8);
    put(&s, crc15(&s), 15);

    /* Five equal bits in a row earn a stuff bit of the opposite level, and
     * that bit is the first of the next run - which is how a stuff bit can
     * itself complete a run of five. */
    stuffed = s.n;
    for (unsigned i = 0; i < s.n; i++) {
        if (s.bit[i] == last) {
            run++;
        } else {
            last = s.bit[i];
            run = 1;
        }
        if (run == 5) {
            stuffed++;
            last = (uint8_t)!last;
            run = 1;
        }
    }
    return stuffed + FIXED_TAIL_BITS;
}

uint64_t can_load_due_us(uint64_t bits_before, uint32_t bitrate,
                         unsigned percent) {
    if (!bitrate || !percent)
        return 0;
    return bits_before * 100000000ull / ((uint64_t)bitrate * percent);
}

unsigned can_load_permille(uint64_t bits, uint64_t us, uint32_t bitrate) {
    if (!us || !bitrate)
        return 0;
    return (unsigned)(bits * 1000000000ull / (us * bitrate));
}

void can_load_payload(uint32_t counter, uint8_t data[8]) {
    uint32_t inverse = ~counter;

    for (unsigned i = 0; i < CAN_LOAD_COUNTER_BYTES; i++) {
        unsigned shift = 8u * (CAN_LOAD_COUNTER_BYTES - 1u - i);

        data[i] = (uint8_t)(counter >> shift);
        data[i + CAN_LOAD_COUNTER_BYTES] = (uint8_t)(inverse >> shift);
    }
}
