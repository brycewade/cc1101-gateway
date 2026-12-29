#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Decoders for messages the CC1101 frames itself (sync word, then a fixed
 * number of bytes). Each checks the message's own checksum. */

typedef struct {
    const char *protocol;
    char id[12];
    char fields[224]; /* JSON object */
} event_t;

/* The radio syncs on the preamble, so these bytes include the rest of it. */
#define FORD_SYNC 0xAAAA
#define FORD_LEN  26
bool ford_tpms_decode(const uint8_t *raw, event_t *out);

/* BMW Gen2 and Gen3. Syncs on the preamble like the Ford. */
#define BMW_SYNC 0xCCCC
#define BMW_LEN  28
bool bmw_tpms_decode(const uint8_t *raw, event_t *out);

#define WH65_SYNC 0x2DD4
#define WH65_LEN  17
bool wh65_decode(const uint8_t *raw, event_t *out);

/* Neptune R900 water meters. */
#define R900_SYNC 0xA966
#define R900_LEN  23
bool r900_decode(const uint8_t *raw, event_t *out);
