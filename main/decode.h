#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    const char *protocol;
    int id;
    int channel;
    bool battery_ok;
    float temperature_c;
    int humidity; /* -1 if the device does not report it */
} reading_t;

typedef struct {
    uint8_t bytes[5];
    int bits;
    int errors; /* checksum failures on full-length rows */
    uint8_t last[5];
    int repeats;
    int64_t last_us;
} row_t;

/* Decoder state for one receiver. Zero-initialize. */
typedef struct {
    bool level;
    uint32_t duration_us;
    uint32_t mark_us;
    int64_t now_us;
    row_t acurite;
    row_t lacrosse;
} decoder_t;

/* Feeds one demodulated level and how long it lasted. Returns true and fills
 * *out once per transmission, when a second identical valid row arrives. */
bool decoder_feed(decoder_t *d, bool level, uint32_t duration_us, reading_t *out);
