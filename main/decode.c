/* SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Timings, field layouts and lfsr_digest8*() come from rtl_433
 * (https://github.com/merbanan/rtl_433), src/devices/acurite.c,
 * src/devices/lacrosse_tx141x.c and src/bit_util.c. */
#include "decode.h"

#include <string.h>

#define GLITCH_US        80
#define REPEAT_WINDOW_US 2000000

static uint8_t lfsr_digest8(const uint8_t *msg, int bytes, uint8_t gen, uint8_t key)
{
    uint8_t sum = 0;
    for (int k = 0; k < bytes; k++) {
        for (int i = 7; i >= 0; i--) {
            if ((msg[k] >> i) & 1) {
                sum ^= key;
            }
            key = (key & 1) ? (key >> 1) ^ gen : key >> 1;
        }
    }
    return sum;
}

static uint8_t lfsr_digest8_reflect(const uint8_t *msg, int bytes, uint8_t gen, uint8_t key)
{
    uint8_t sum = 0;
    for (int k = bytes - 1; k >= 0; k--) {
        for (int i = 0; i < 8; i++) {
            if ((msg[k] >> i) & 1) {
                sum ^= key;
            }
            key = (key & 0x80) ? (key << 1) ^ gen : key << 1;
        }
    }
    return sum;
}

static void add_bit(row_t *r, int bit)
{
    if (r->bits < 40) {
        uint8_t mask = 0x80 >> (r->bits % 8);
        uint8_t *b = &r->bytes[r->bits / 8];
        *b = bit ? *b | mask : *b & ~mask;
    }
    r->bits++;
}

/* True on the second identical row of a transmission, and only then. */
static bool confirmed(row_t *r, int len, int64_t now)
{
    if (r->repeats && now - r->last_us < REPEAT_WINDOW_US && !memcmp(r->last, r->bytes, len)) {
        r->repeats++;
    } else {
        memcpy(r->last, r->bytes, len);
        r->repeats = 1;
    }
    r->last_us = now;
    return r->repeats == 2;
}

/* Fixed pulse; a 2 ms gap is 0, 4 ms is 1, and about 8 ms ends the row. */
static bool acurite_606tx(decoder_t *d, uint32_t mark, uint32_t space, reading_t *out)
{
    row_t *r = &d->acurite;
    if (mark < 200 || mark > 1200) {
        r->bits = 0;
        return false;
    }
    if (space >= 1500 && space < 5000) {
        add_bit(r, space >= 3000);
        return false;
    }
    int bits = r->bits;
    r->bits = 0;
    if (space < 7000 || bits < 32 || bits > 33) {
        return false;
    }
    const uint8_t *b = r->bytes;
    if (!(b[0] | b[1] | b[2] | b[3])) {
        return false;
    }
    if (lfsr_digest8(b, 3, 0x98, 0xf1) != b[3]) {
        r->errors++;
        return false;
    }
    if (!confirmed(r, 4, d->now_us)) {
        return false;
    }
    int raw = (b[1] & 0x0f) << 8 | b[2];
    *out = (reading_t){
        .protocol = "acurite_606tx",
        .id = b[0],
        .channel = ((b[1] >> 4) & 3) + 1,
        .battery_ok = b[1] >> 7,
        .temperature_c = (raw >= 0x800 ? raw - 0x1000 : raw) * 0.1f,
        .humidity = -1,
    };
    return true;
}

/* 625 us bits: a 208 us pulse is 0 and 417 us is 1. 833 us pulses are sync. */
static bool lacrosse_tx141th(decoder_t *d, uint32_t mark, uint32_t space, reading_t *out)
{
    row_t *r = &d->lacrosse;
    if (mark < 100 || mark > 625) {
        r->bits = 0;
        return false;
    }
    add_bit(r, mark > 312);
    if (r->bits < 40) {
        if (space > 625) {
            r->bits = 0;
        }
        return false;
    }
    int bits = r->bits;
    if (bits > 40) {
        return false;
    }
    const uint8_t *b = r->bytes;
    if (lfsr_digest8_reflect(b, 4, 0x31, 0xf4) != b[4]) {
        r->errors++;
        return false;
    }
    int raw = (b[1] & 0x0f) << 8 | b[2];
    float temp = (raw - 500) * 0.1f;
    if (b[0] == 0 || b[3] == 0 || b[3] > 100 || temp < -40 || temp > 140 ||
        !confirmed(r, 5, d->now_us)) {
        return false;
    }
    *out = (reading_t){
        .protocol = "lacrosse_tx141thbv2",
        .id = b[0],
        .channel = (b[1] >> 4) & 3,
        .battery_ok = !(b[1] >> 7),
        .temperature_c = temp,
        .humidity = b[3],
    };
    return true;
}

bool decoder_feed(decoder_t *d, bool level, uint32_t duration_us, reading_t *out)
{
    d->now_us += duration_us;

    /* Absorb glitches into the level they interrupted. */
    if (level == d->level || duration_us < GLITCH_US) {
        d->duration_us += duration_us;
        return false;
    }
    bool ended = d->level;
    uint32_t ended_us = d->duration_us;
    d->level = level;
    d->duration_us = duration_us;

    if (ended) {
        d->mark_us = ended_us;
        return false;
    }
    return acurite_606tx(d, d->mark_us, ended_us, out) ||
           lacrosse_tx141th(d, d->mark_us, ended_us, out);
}
