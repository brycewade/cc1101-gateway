/* Host tests: cc -Wall -Wextra test/test_packet.c -o build/test_packet && build/test_packet
 * Weather and BMW frames are rtl_433's documented examples. Ford frames are built from
 * decoded rtl_433 readings with a made-up sensor ID. Water meter frames have
 * made-up IDs and checksums from a separate encoder, which was checked against
 * real meters. */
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

/* Loads recorded chips (hex) after `skip` of them, as if the radio synced there. */
static void bmw_raw(uint8_t *raw, const char *hex, int skip, int invert)
{
    int total = strlen(hex) * 4;
    memset(raw, 0, BMW_LEN);
    for (int i = 0; i < BMW_LEN * 8; i++) {
        int at = skip + i, chip = rand() & 1;
        if (at < total) {
            char digit[2] = {hex[at / 4]};
            chip = (strtol(digit, NULL, 16) >> (3 - at % 4) & 1) ^ invert;
        }
        raw[i / 8] |= chip << (7 - i % 8);
    }
}

/* Tries every place in the recording where the radio could sync. */
static bool bmw_all(const char *hex, const char *id, const char *fields)
{
    int total = 0, good = 0;
    for (int invert = 0; invert < 2; invert++) {
        unsigned window = 0;
        for (int i = 0; i < 36; i++) {
            char digit[2] = {hex[i / 4]};
            window = (window << 1 | ((strtol(digit, NULL, 16) >> (3 - i % 4) & 1) ^ invert)) & 0xFFFF;
            if (i < 15 || window != BMW_SYNC) {
                continue;
            }
            uint8_t raw[BMW_LEN];
            event_t e = {0};
            bmw_raw(raw, hex, i + 1, invert);
            total++;
            good += bmw_tpms_decode(raw, &e) && !strcmp(e.id, id) && !strcmp(e.fields, fields);
        }
    }
    printf("     %d of %d sync positions: %s %s\n", good, total, id, fields);
    return total >= 4 && good == total;
}

static void from_hex(uint8_t *out, const char *hex)
{
    for (int i = 0; hex[2 * i]; i++) {
        char byte[3] = {hex[2 * i], hex[2 * i + 1]};
        out[i] = strtol(byte, NULL, 16);
    }
}

static bool meter(const char *hex, const char *id, const char *fields)
{
    uint8_t raw[R900_LEN];
    event_t e = {0};
    from_hex(raw, hex);
    bool ok = r900_decode(raw, &e);
    printf("     %s %s\n", e.id, e.fields);
    return ok && !strcmp(e.id, id) && !strcmp(e.fields, fields);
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
    int weather = 0, bmw = 0;
    uint8_t wide[BMW_LEN];
    for (int i = 0; i < 5000000; i++) {
        for (int k = 0; k < FORD_LEN; k++) {
            raw[k] = rand() >> 8;
        }
        accepted += ford_tpms_decode(raw, &e);
        weather += wh65_decode(raw, &e);
        for (int k = 0; k < BMW_LEN; k++) {
            wide[k] = rand() >> 8;
        }
        bmw += bmw_tpms_decode(wide, &e);
    }
    check("5M random packets give no ford", accepted == 0);
    check("5M random packets give no bmw", bmw == 0);
    /* 24 bits of checking: 0.3 expected. */
    check("5M random packets give almost no wh65", weather <= 3);

    /* Off-air recordings from rtl_433 issues 2893 and 3300. */
    static const char gen3[] = "cccccccd54cab4aaccab4d34acab5332ccd55552aaacd4cccb4d4";
    static const char gen2[] = "19999999a99aaa695a5a96665a95aa66655556956699a969ac";
    static const char gen2_warm[] = "19999999a99aaa695a5a96665a9596aaa55556956966a69a6c";
    check("bmw gen3", bmw_all(gen3, "475066733", "{\"pressure_psi\":2.2,\"temperature_c\":22}"));
    check("bmw gen2", bmw_all(gen2, "2016717182", "{\"pressure_psi\":37.3,\"temperature_c\":23}"));
    check("bmw gen2, 260 kPa 24 C", bmw_all(gen2_warm, "2016717182", "{\"pressure_psi\":37.7,\"temperature_c\":24}"));
    bmw_raw(wide, gen2, 31, 0); /* 4 chips of the start marker, then 160 of message */
    check("bmw, unchanged copy accepted", bmw_tpms_decode(wide, &e));
    accepted = 0;
    for (int i = 0; i < 164; i++) {
        bmw_raw(wide, gen2, 31, 0);
        wide[i / 8] ^= 1 << (7 - i % 8);
        accepted += bmw_tpms_decode(wide, &e);
    }
    check("bmw, any flipped chip rejected", accepted == 0);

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

    static const char leaking[] = "69655939c6369333653c353a33933a6a3365c965a36c55";
    check("r900", meter(leaking, "1500000001",
                        "{\"consumption\":123456,\"leak\":3,\"leak_now\":1,\"no_use\":2,\"backflow\":1}"));
    check("r900, consumption over 24 bits",
          meter("69655939c6369333cc3c333333333ca935336c33a565c6", "1500000002",
                "{\"consumption\":16777716,\"leak\":0,\"leak_now\":0,\"no_use\":0,\"backflow\":0}"));
    check("r900, decimal digits",
          meter("69655a65a53aaa33a935333356395a3335953633a56a56", "1400000003", "{\"consumption\":105500}"));
    /* Swapping a whole digit keeps the chips valid, so only the checksum can object. */
    static const uint8_t digits[] = {3, 5, 6, 12, 10, 9};
    uint8_t m[R900_LEN];
    from_hex(m, leaking);
    accepted = 0;
    for (int i = 4; i < R900_LEN * 2; i++) {
        uint8_t was = m[i / 2];
        int shift = i % 2 ? 0 : 4;
        for (int d = 0; d < 6; d++) {
            m[i / 2] = (was & ~(0x0F << shift)) | digits[d] << shift;
            accepted += m[i / 2] != was && r900_decode(m, &e);
        }
        m[i / 2] = was;
    }
    check("r900, any changed digit rejected", accepted == 0);
    accepted = 0;
    for (int i = 0; i < 20000000; i++) {
        for (int k = 2; k < R900_LEN; k++) {
            m[k] = digits[(rand() >> 8) % 6] << 4 | digits[(rand() >> 8) % 6];
        }
        accepted += r900_decode(m, &e);
    }
    /* 25 bits of checking, and few random digit pairs are all valid: 0.05 expected. */
    check("20M random digit strings give no r900", accepted <= 1);
    return failures != 0;
}
