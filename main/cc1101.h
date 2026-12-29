#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "driver/gpio.h"
#include "esp_err.h"

typedef struct {
    const char *id;
    gpio_num_t cs;
    gpio_num_t gdo0;
    gpio_num_t gdo2;
    uint8_t test0; /* last value written; starts at 0 */
} cc1101_t;

typedef struct {
    uint8_t partnum;
    uint8_t version;
    bool gdo0_ok;
    bool gdo2_ok;
} cc1101_probe_t;

/* Not thread-safe: call every function here from one task. */

/* Deselects every radio, then brings up the shared SPI bus. */
esp_err_t cc1101_bus_init(cc1101_t *radios, int count);

/* Resets the chip and checks SPI access and both GDO wires. Leaves it idle.
 * ESP_ERR_TIMEOUT:          SO never went low (absent, unpowered or miswired)
 * ESP_ERR_INVALID_RESPONSE: register readback mismatch */
esp_err_t cc1101_probe(cc1101_t *radio, cc1101_probe_t *out);

/* Configures a probed radio for raw OOK reception. Demodulated data appears on
 * GDO0. Every register is read back and checked. */
esp_err_t cc1101_start_ook_rx(cc1101_t *radio, uint32_t freq_hz);

typedef struct {
    uint8_t rate_exponent; /* MDMCFG4, low half */
    uint8_t rate_mantissa; /* MDMCFG3 */
    uint8_t deviation;     /* DEVIATN; 0 means OOK rather than 2-FSK */
    uint16_t sync;
    uint8_t length; /* bytes after the sync word, at most CC1101_MAX_PACKET */
} cc1101_format_t;

#define CC1101_MAX_PACKET 30

/* Configures a probed radio to receive fixed-length packets into its
 * FIFO, with 325 kHz bandwidth. GDO2 goes high when one is waiting. */
esp_err_t cc1101_start_packet_rx(cc1101_t *radio, uint32_t freq_hz, const cc1101_format_t *format);

/* Fetches one packet if a whole one has arrived. Uses no SPI until then. */
esp_err_t cc1101_read_packet(cc1101_t *radio, uint8_t *data, uint8_t length, bool *got, int *dbm);

/* Moves a receiving radio to another frequency and waits until its signal
 * strength reading is usable, about 1.5 ms in all. */
esp_err_t cc1101_tune(cc1101_t *radio, uint32_t freq_hz);

esp_err_t cc1101_read_rssi(cc1101_t *radio, int *dbm);
