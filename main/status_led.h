#pragma once

#include "esp_err.h"

/* Consecutive stages use very different hues so each change is obvious. */
typedef enum {
    LED_BOOT,        /* white */
    LED_WIFI,        /* blue: joining Wi-Fi or waiting for DHCP */
    LED_TIME,        /* yellow: have an IP, waiting for time sync */
    LED_MQTT,        /* magenta: have time, connecting to the broker */
    LED_ONLINE,      /* green: broker accepted us */
    LED_CONFIG_ERROR /* blinking red: not provisioned, or bad settings */
} led_stage_t;

esp_err_t status_led_init(void);
void status_led_set(led_stage_t stage);
