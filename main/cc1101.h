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

esp_err_t cc1101_read_rssi(cc1101_t *radio, int *dbm);
