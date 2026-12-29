#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "cc1101.h"

typedef struct {
    uint32_t freq_hz;
    int rssi_dbm; /* strongest */
    int duration_ms;
    uint32_t edges; /* on/off changes: near zero suggests FSK or a plain carrier */
} activity_t;

typedef struct {
    uint32_t sweeps;
    uint32_t found;
    uint32_t rejected; /* too brief, or a stuck reading */
    uint32_t errors;
} sweep_stats_t;

/* Checks the next channel, about 1.5 ms. If it is well above its usual level,
 * stays until the signal ends (at most 500 ms), then returns true and fills
 * *out. edges() returns a running count of data edges from this radio. */
bool sweep_step(cc1101_t *radio, uint32_t (*edges)(void), activity_t *out);

/* Where the radio is tuned now. */
uint32_t sweep_freq_hz(void);

sweep_stats_t sweep_stats(void);
