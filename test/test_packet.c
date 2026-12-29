/* Host tests: cc -Wall -Wextra test/test_packet.c -o build/test_packet && build/test_packet
 * Weather frames are rtl_433's documented examples. Ford frames are built from
 * decoded rtl_433 readings with a made-up sensor ID. */
#include <stdlib.h>

#include "../main/packet.c"

static int failures;

static void check(const char *what, bool ok)
{
    printf("%s %s\n", ok ? "ok  " : "FAIL", what);
    failures += !ok;
}

/* What the FIFO holds when the radio syncs `left` chips before the message. */
static void ford_raw(uint8_t *raw, const uint8_t *msg, int left, int invert)
{
    int chips[FORD_LEN * 8 + 32], n = 0;
    for (int i = 0; i < left; i++) {
        /* Preamble ...aaa9: alternating, then the last two chips swap. */
        int from_end = left - 1 - i;
        chips[n++] = from_end == 0 ? 1 : from_end == 1 ? 0 : from_end % 2;
    }
    for (int i = 0; i < 64; i++) {
        int bit = bit_at(msg, i);
        chips[n++] = !bit;
        chips[n++] = bit;
    }
    while (n < FORD_LEN * 8) {
        chips[n++] = rand() & 1;
    }
    memset(raw, 0, FORD_LEN);
    for (int i = 0; i < FORD_LEN * 8; i++) {
        raw[i / 8] |= (chips[i] ^ invert) << (7 - i % 8);
    }
}

int main(void)
{
    event_t e;
    uint8_t raw[FORD_LEN];
    uint8_t msg[8] = {0x01, 0x23, 0xAB, 0xCD, 0x7D, 0x46, 0x06};
    for (int i = 0; i < 7; i++) {
        msg[7] += msg[i];
    }
    for (int invert = 0; invert < 2; invert++) {
        int good = 0, total = 0;
        /* The preamble follows on from sync 0xAAAA, so this fixes odd or even. */
        for (int left = 2 + invert; left <= 48; left += 2, total++) {
            ford_raw(raw, msg, left, invert);
            good += ford_tpms_decode(raw, &e) && !strcmp(e.id, "0123abcd") &&
                    !strcmp(e.fields, "{\"pressure_psi\":31.25,\"temperature_c\":14,\"moving\":false,\"learn\":false}");
        }
        printf("     %d of %d sync positions\n", good, total);
        check(invert ? "ford, inverted" : "ford", good == total);
    }
    int accepted = 0;
    for (int i = 0; i < 128; i++) {
        ford_raw(raw, msg, 16, 0);
        raw[(16 + i) / 8] ^= 1 << (7 - (16 + i) % 8);
        accepted += ford_tpms_decode(raw, &e);
    }
    check("ford, any flipped chip rejected", accepted == 0);
    accepted = 0;
    int weather = 0;
    for (int i = 0; i < 5000000; i++) {
        for (int k = 0; k < FORD_LEN; k++) {
            raw[k] = rand() >> 8;
        }
        accepted += ford_tpms_decode(raw, &e);
        weather += wh65_decode(raw, &e);
    }
    check("5M random packets give no ford", accepted == 0);
    /* 24 bits of checking: 0.3 expected. */
    check("5M random packets give almost no wh65", weather <= 3);

    uint8_t w1[] = {0x24, 0x50, 0x67, 0xe2, 0x87, 0x41, 0, 0, 0, 1, 0, 2, 0, 0, 0, 0x8c, 0x14};
    check("wh65", wh65_decode(w1, &e) && !strcmp(e.id, "80"));
    printf("     %s\n", e.fields);
    uint8_t w2[] = {0x24, 0xbf, 0x0a, 0xe2, 0x06, 0x4e, 8, 2, 0, 0x4a, 0, 1, 0, 0, 0, 0x8f, 0x07};
    check("wh24 example: 11.8 C 78% 266 deg", wh65_decode(w2, &e) && strstr(e.fields, "\"temperature_c\":11.8,\"humidity_pct\":78,\"wind_dir_deg\":266"));
    accepted = 0;
    for (int i = 0; i < 17 * 8; i++) {
        w1[i / 8] ^= 1 << i % 8;
        accepted += wh65_decode(w1, &e);
        w1[i / 8] ^= 1 << i % 8;
    }
    check("wh65, any flipped bit rejected", accepted == 0);
    return failures != 0;
}
