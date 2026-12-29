#pragma once

#include "decode.h"
#include "driver/gpio.h"
#include "esp_err.h"

typedef struct {
    uint32_t edges;
    uint32_t dropped;
    int acurite_errors;
    int lacrosse_errors;
} capture_stats_t;

/* Called from the capture task for each decoded transmission. */
typedef void (*capture_cb_t)(int radio, const reading_t *reading);

/* Times the edges on each data pin and decodes them, in a task on core 1.
 * Entries of GPIO_NUM_NC are skipped. */
esp_err_t capture_start(const gpio_num_t *data_pins, int count, capture_cb_t cb);

capture_stats_t capture_stats(int radio);
