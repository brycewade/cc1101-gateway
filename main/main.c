#include <inttypes.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

#include "capture.h"
#include "cc1101.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "network.h"
#include "nvs_flash.h"
#include "status_led.h"

#define REPEAT_WINDOW_US (5 * 1000 * 1000)

static const char *TAG = "gateway";

static cc1101_t radios[] = {
    {.id = "rf1", .cs = GPIO_NUM_10, .gdo0 = GPIO_NUM_4, .gdo2 = GPIO_NUM_14},
    {.id = "rf2", .cs = GPIO_NUM_9, .gdo0 = GPIO_NUM_5, .gdo2 = GPIO_NUM_15},
    {.id = "rf3", .cs = GPIO_NUM_8, .gdo0 = GPIO_NUM_6, .gdo2 = GPIO_NUM_16},
    {.id = "rf4", .cs = GPIO_NUM_7, .gdo0 = GPIO_NUM_17, .gdo2 = GPIO_NUM_18},
};
#define RADIO_COUNT ((int)(sizeof(radios) / sizeof(radios[0])))

/* Experiment: all four radios on the thermometers. RF1 and RF4 match so the
 * modules can be compared; RF2 and RF3 sit either side to check the tuning. */
static const uint32_t freq_hz[RADIO_COUNT] = {433920000, 433800000, 434040000, 433920000};

static uint32_t boot_count;
static bool networked;

static uint32_t next_boot_count(void)
{
    uint32_t n = 0;
    nvs_handle_t nvs;
    ESP_ERROR_CHECK(nvs_open("gateway", NVS_READWRITE, &nvs));
    nvs_get_u32(nvs, "boots", &n);
    ESP_ERROR_CHECK(nvs_set_u32(nvs, "boots", ++n));
    ESP_ERROR_CHECK(nvs_commit(nvs));
    nvs_close(nvs);
    return n;
}

/* Several radios can hear the same transmission; publish it once. */
static bool is_repeat(const reading_t *r)
{
    static struct {
        reading_t reading;
        int64_t at;
    } recent[8];
    static int next;

    int64_t now = esp_timer_get_time();
    for (int i = 0; i < 8; i++) {
        const reading_t *o = &recent[i].reading;
        if (o->protocol == r->protocol && o->id == r->id && o->channel == r->channel &&
            o->temperature_c == r->temperature_c && o->humidity == r->humidity &&
            now - recent[i].at < REPEAT_WINDOW_US) {
            return true;
        }
    }
    recent[next].reading = *r;
    recent[next].at = now;
    next = (next + 1) % 8;
    return false;
}

static void on_reading(int radio, const reading_t *r)
{
    static uint32_t sequence;

    ESP_LOGI(TAG, "%s heard %s id=%d ch=%d battery=%s %.1f C humidity=%d", radios[radio].id,
             r->protocol, r->id, r->channel, r->battery_ok ? "ok" : "low", r->temperature_c,
             r->humidity);
    if (!networked || is_repeat(r)) {
        return;
    }

    char observed[32] = "null";
    if (network_time_valid()) {
        time_t now = time(NULL);
        struct tm utc;
        gmtime_r(&now, &utc);
        strftime(observed, sizeof(observed), "\"%Y-%m-%dT%H:%M:%SZ\"", &utc);
    }
    char humidity[32] = "";
    if (r->humidity >= 0) {
        snprintf(humidity, sizeof(humidity), ",\"humidity_pct\":%d", r->humidity);
    }
    char topic[64];
    snprintf(topic, sizeof(topic), "devices/%s/%d/event", r->protocol, r->id);
    char json[448];
    snprintf(json, sizeof(json),
             "{\"schema\":1,\"event_id\":\"%s-boot%" PRIu32 "-%" PRIu32 "\",\"observed_at\":%s,"
             "\"uptime_ms\":%lld,\"radio_id\":\"%s\",\"frequency_hz\":%" PRIu32 ","
             "\"protocol\":\"%s\",\"device_id\":\"%d\",\"fields\":{\"channel\":%d,"
             "\"battery_ok\":%s,\"temperature_c\":%.1f%s}}",
             network_gateway_id(), boot_count, ++sequence, observed,
             (long long)(esp_timer_get_time() / 1000), radios[radio].id, freq_hz[radio],
             r->protocol, r->id, r->channel, r->battery_ok ? "true" : "false", r->temperature_c,
             humidity);
    if (!network_publish(topic, json)) {
        ESP_LOGW(TAG, "reading not published: queue full or MQTT not started");
    }
}

static bool start_radio(int i)
{
    cc1101_probe_t p = {0};
    esp_err_t err = cc1101_probe(&radios[i], &p);
    if (err == ESP_OK && !p.gdo0_ok) {
        err = ESP_ERR_INVALID_RESPONSE;
    }
    if (err == ESP_OK) {
        err = cc1101_start_ook_rx(&radios[i], freq_hz[i]);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "%s not available: %s", radios[i].id, esp_err_to_name(err));
        return false;
    }
    ESP_LOGI(TAG, "%s receiving at %" PRIu32 " Hz (version=0x%02x gdo2=%s)", radios[i].id,
             freq_hz[i], p.version, p.gdo2_ok ? "ok" : "FAIL");
    return true;
}

void app_main(void)
{
    ESP_ERROR_CHECK(status_led_init());
    ESP_ERROR_CHECK(nvs_flash_init());
    boot_count = next_boot_count();
    ESP_ERROR_CHECK(cc1101_bus_init(radios, RADIO_COUNT));
    networked = network_start() == ESP_OK;
    if (!networked) {
        ESP_LOGE(TAG, "no usable network settings: run provision.py");
        status_led_set(LED_CONFIG_ERROR);
    }

    gpio_num_t pins[RADIO_COUNT];
    for (int i = 0; i < RADIO_COUNT; i++) {
        pins[i] = start_radio(i) ? radios[i].gdo0 : GPIO_NUM_NC;
    }
    ESP_ERROR_CHECK(capture_start(pins, RADIO_COUNT, on_reading));

    uint32_t last_edges[RADIO_COUNT] = {0};
    while (true) {
        vTaskDelay(pdMS_TO_TICKS(10000));
        for (int i = 0; i < RADIO_COUNT; i++) {
            int rssi = 0;
            if (pins[i] == GPIO_NUM_NC || cc1101_read_rssi(&radios[i], &rssi) != ESP_OK) {
                continue;
            }
            capture_stats_t s = capture_stats(i);
            ESP_LOGI(TAG, "%s rssi=%d dBm edges/s=%" PRIu32 " dropped=%" PRIu32
                     " checksum_errors=%d/%d", radios[i].id, rssi, (s.edges - last_edges[i]) / 10,
                     s.dropped, s.acurite_errors, s.lacrosse_errors);
            last_edges[i] = s.edges;
        }
    }
}
