#pragma once

#include <stdbool.h>

#include "esp_err.h"

/* Needs nvs_flash_init() first. Loads the provisioned settings, then brings up Wi-Fi, time and MQTT in the
 * background. Returns an error only if the settings are missing or invalid. */
esp_err_t network_start(void);

bool network_time_valid(void);

/* Queues a QoS 1 message under home/rf/<gateway>/. Messages survive a broker
 * outage up to a size limit. Returns false if this one was dropped. */
bool network_publish(const char *subtopic, const char *json);

/* The provisioned gateway name. Valid only if network_start() succeeded. */
const char *network_gateway_id(void);
