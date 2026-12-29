/* Message formats are from rtl_433 (GPL-2.0-or-later): tpms_ford.c by
 * Christian W. Zuckschwerdt, tpms_bmw_g3.c by Bruno OCTAU and fineoffset.c by
 * its contributors. */
#include "packet.h"

#include <stdio.h>
#include <string.h>

static int bit_at(const uint8_t *b, int i)
{
    return b[i / 8] >> (7 - i % 8) & 1;
}

static bool ford_fields(const uint8_t *b, event_t *out)
{
    uint8_t sum = 0;
    for (int i = 0; i < 7; i++) {
        sum += b[i];
    }
    int state = b[6] & 0x4C;
    /* The checksum is weak, so also reject flags no real sensor sends. */
    if (sum != b[7] || (b[6] & 0x90) || (state != 0x08 && state != 0x04 && state != 0x44)) {
        return false;
    }
    char temperature[32] = "";
    if (!(b[5] & 0x80)) {
        snprintf(temperature, sizeof(temperature), ",\"temperature_c\":%d", b[5] - 56);
    }
    out->protocol = "ford_tpms";
    snprintf(out->id, sizeof(out->id), "%02x%02x%02x%02x", b[0], b[1], b[2], b[3]);
    snprintf(out->fields, sizeof(out->fields), "{\"pressure_psi\":%.2f%s,\"moving\":%s,\"learn\":%s}",
             ((b[6] & 0x20) << 3 | b[4]) * 0.25, temperature, state == 0x44 ? "true" : "false",
             state == 0x08 ? "true" : "false");
    return true;
}

bool ford_tpms_decode(const uint8_t *raw, event_t *out)
{
    /* The sync word may have used up part of the start marker: put it back. */
    uint8_t b[FORD_LEN + 2] = {FORD_SYNC >> 8, FORD_SYNC & 0xFF};
    memcpy(b + 2, raw, FORD_LEN);

    unsigned window = 0;
    for (int i = 0; i + 128 < (int)sizeof(b) * 8; i++) {
        window = (window << 1 | bit_at(b, i)) & 0xFFFF;
        /* Which way round the bits are depends on which FSK tone means 1. */
        int invert = window == 0x5556;
        if (i < 15 || (!invert && window != 0xAAA9)) {
            continue;
        }
        uint8_t msg[8] = {0};
        int n = 0;
        for (; n < 64; n++) {
            int first = bit_at(b, i + 1 + 2 * n), second = bit_at(b, i + 2 + 2 * n);
            if (first == second) {
                break; /* not Manchester */
            }
            msg[n / 8] |= (second ^ invert) << (7 - n % 8);
        }
        if (n == 64 && ford_fields(msg, out)) {
            return true;
        }
    }
    return false;
}

static uint16_t crc16(const uint8_t *b, int len)
{
    uint16_t crc = 0;
    for (int i = 0; i < len; i++) {
        crc ^= b[i] << 8;
        for (int k = 0; k < 8; k++) {
            crc = crc & 0x8000 ? crc << 1 ^ 0x1021 : crc << 1;
        }
    }
    return crc;
}

bool bmw_tpms_decode(const uint8_t *raw, event_t *out)
{
    /* As for the Ford, the sync word may be part of the start marker. */
    uint8_t b[BMW_LEN + 2] = {BMW_SYNC >> 8, BMW_SYNC & 0xFF};
    memcpy(b + 2, raw, BMW_LEN);
    const int chips = sizeof(b) * 8;

    unsigned window = 0;
    for (int i = 0; i < chips; i++) {
        window = (window << 1 | bit_at(b, i)) & 0xFFFF;
        if (i < 15 || (window != 0xCCCD && window != 0x3332)) {
            continue;
        }
        /* Differential Manchester: the level always changes between bits, and
         * changes mid-bit for a 0. Works either way round. */
        uint8_t msg[11] = {0};
        int n = 0, last = bit_at(b, i);
        for (int at = i + 1; n < 88 && at + 1 < chips; n++, at += 2) {
            int first = bit_at(b, at), second = bit_at(b, at + 1);
            if (first == last) {
                break;
            }
            msg[n / 8] |= (first == second) << (7 - n % 8);
            last = second;
        }
        /* Gen3 has one more byte of flags than Gen2. */
        if ((n < 88 || crc16(msg, 11)) && (n < 80 || crc16(msg, 10))) {
            continue;
        }
        out->protocol = "bmw_tpms";
        /* Decimal, as printed on the sensor and reported by rtl_433. */
        snprintf(out->id, sizeof(out->id), "%lu",
                 (unsigned long)msg[0] << 24 | msg[1] << 16 | msg[2] << 8 | msg[3]);
        snprintf(out->fields, sizeof(out->fields), "{\"pressure_psi\":%.1f,\"temperature_c\":%d}",
                 (msg[4] - 43) * 2.5 / 6.894757, msg[5] - 40);
        return true;
    }
    return false;
}

bool wh65_decode(const uint8_t *b, event_t *out)
{
    uint8_t crc = 0, sum = 0;
    for (int i = 0; i < 16; i++) {
        sum += b[i];
        crc ^= b[i];
        for (int k = 0; k < 8; k++) {
            crc = crc & 0x80 ? crc << 1 ^ 0x31 : crc << 1;
        }
    }
    if (b[0] != 0x24 || crc != 0 || sum != b[16]) {
        return false;
    }
    out->protocol = "fineoffset_wh65";
    snprintf(out->id, sizeof(out->id), "%d", b[1]);

    char *f = out->fields;
    size_t size = sizeof(out->fields);
    int n = snprintf(f, size, "{\"battery_ok\":%s,\"rain_mm\":%.1f", b[3] & 0x08 ? "false" : "true",
                     (b[8] << 8 | b[9]) * 0.254);
    int temperature = (b[3] & 0x07) << 8 | b[4];
    if (temperature != 0x7FF) {
        n += snprintf(f + n, size - n, ",\"temperature_c\":%.1f", (temperature - 400) * 0.1);
    }
    if (b[5] != 0xFF) {
        n += snprintf(f + n, size - n, ",\"humidity_pct\":%d", b[5]);
    }
    int direction = (b[3] & 0x80) << 1 | b[2];
    if (direction != 0x1FF) {
        n += snprintf(f + n, size - n, ",\"wind_dir_deg\":%d", direction);
    }
    int wind = (b[3] & 0x10) << 4 | b[6];
    if (wind != 0x1FF) {
        n += snprintf(f + n, size - n, ",\"wind_avg_m_s\":%.1f", wind * 0.125 * 0.51);
    }
    if (b[7] != 0xFF) {
        n += snprintf(f + n, size - n, ",\"wind_gust_m_s\":%.1f", b[7] * 0.51);
    }
    snprintf(f + n, size - n, "}");
    return true;
}
