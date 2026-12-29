/* Host tests: cc -Wall -Wextra -I main test/test_decode.c -o build/t && build/t
 * Signals are synthesized from rtl_433's timings, not recorded off the air. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../main/decode.c"

static decoder_t dec;
static reading_t got;
static int count, failures, jitter;

static void feed(bool level, int us)
{
    if (jitter) {
        us += rand() % (2 * jitter + 1) - jitter;
    }
    count += decoder_feed(&dec, level, us, &got);
}

static void noise(int edges)
{
    for (int i = 0; i < edges; i++) {
        count += decoder_feed(&dec, i & 1, 30 + rand() % 900, &got);
    }
}

static void send_acurite(const uint8_t *b, int rows)
{
    for (int r = 0; r < rows; r++) {
        for (int i = 0; i < 32; i++) {
            feed(1, 500);
            feed(0, (b[i / 8] >> (7 - i % 8)) & 1 ? 4000 : 2000);
        }
        feed(1, 500);
        feed(0, 8500);
    }
}

static void send_lacrosse(const uint8_t *b, int rows)
{
    for (int r = 0; r < rows; r++) {
        for (int i = 0; i < 4; i++) {
            feed(1, 833);
            feed(0, 833);
        }
        for (int i = 0; i < 40; i++) {
            int bit = (b[i / 8] >> (7 - i % 8)) & 1;
            feed(1, bit ? 417 : 208);
            feed(0, bit ? 208 : 417);
        }
    }
    feed(1, 833);
}

static void reset(void)
{
    memset(&dec, 0, sizeof(dec));
    memset(&got, 0, sizeof(got));
    count = 0;
}

static void check(const char *name, bool ok)
{
    printf("%s %s\n", ok ? "ok  " : "FAIL", name);
    failures += !ok;
}

int main(void)
{
    uint8_t a[4] = {120, 0x80, 51, 0};
    a[3] = lfsr_digest8(a, 3, 0x98, 0xf1);
    uint8_t cold[4] = {120, 0x9f, 0x9c, 0}; /* -10.0 C, channel 2 */
    cold[3] = lfsr_digest8(cold, 3, 0x98, 0xf1);
    uint8_t l[5] = {102, 0x80 | (577 >> 8), 577 & 0xff, 53, 0};
    l[4] = lfsr_digest8_reflect(l, 4, 0x31, 0xf4);

    for (jitter = 0; jitter <= 60; jitter += 60) {
        reset(); noise(500); send_acurite(a, 6); noise(500);
        check("acurite 5.1 C, one report", count == 1 && got.id == 120 && got.channel == 1 &&
              got.battery_ok && got.humidity == -1 && fabsf(got.temperature_c - 5.1f) < .01f);
        reset(); send_acurite(cold, 6); noise(10);
        check("acurite -10.0 C", count == 1 && got.channel == 2 && fabsf(got.temperature_c + 10) < .01f);
        reset(); noise(500); send_lacrosse(l, 12); noise(500);
        check("lacrosse 7.7 C 53%, one report", count == 1 && got.id == 102 && got.channel == 0 &&
              !got.battery_ok && got.humidity == 53 && fabsf(got.temperature_c - 7.7f) < .01f);
    }
    jitter = 0;
    reset(); send_acurite(a, 1); noise(10);
    check("single row is not reported", count == 0);
    a[2] ^= 1; l[2] ^= 1;
    reset(); send_acurite(a, 6); noise(10);
    check("acurite flipped bit rejected", count == 0 && dec.acurite.errors >= 5);
    reset(); send_lacrosse(l, 12); noise(10);
    check("lacrosse flipped bit rejected", count == 0 && dec.lacrosse.errors >= 11);
    reset(); noise(20000000);
    check("20M noise edges give nothing", count == 0);
    return failures != 0;
}
