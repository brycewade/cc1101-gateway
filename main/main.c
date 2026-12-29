#include <inttypes.h>
#include <stdatomic.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

#include "capture.h"
#include "cc1101.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "network.h"
#include "nvs_flash.h"
#include "packet.h"
#include "status_led.h"
#include "sweep.h"

#define REPEAT_WINDOW_US (5 * 1000 * 1000)

static const char *TAG = "gateway";

static cc1101_t radios[] = {
    {.id = "rf1", .cs = GPIO_NUM_10, .gdo0 = GPIO_NUM_4, .gdo2 = GPIO_NUM_14},
    {.id = "rf2", .cs = GPIO_NUM_9, .gdo0 = GPIO_NUM_5, .gdo2 = GPIO_NUM_15},
    {.id = "rf3", .cs = GPIO_NUM_8, .gdo0 = GPIO_NUM_6, .gdo2 = GPIO_NUM_16},
    {.id = "rf4", .cs = GPIO_NUM_7, .gdo0 = GPIO_NUM_17, .gdo2 = GPIO_NUM_18},
};
#define RADIO_COUNT ((int)(sizeof(radios) / sizeof(radios[0])))

enum { RF1, RF2, RF3, RF4 }; /* BMW tires, Ford tires, water meters, sweep */

/* RF4's is only where it starts. */
static const uint32_t freq_hz[RADIO_COUNT] = {433920000, 315000000, 915000000, 433920000};

/* Bit rates 19.2, 19.2 and 32.7 kbps. Deviations 57 and 76 kHz, then OOK. */
static const cc1101_format_t bmw = {9, 0x84, 0x51, BMW_SYNC, BMW_LEN};
static const cc1101_format_t ford = {9, 0x84, 0x54, FORD_SYNC, FORD_LEN};
/* The meters hop between about 50 channels. RF3 stays put and hears each one
 * when it comes past. */
static const cc1101_format_t r900 = {10, 0x4A, 0, R900_SYNC, R900_LEN};

static uint32_t packets[RADIO_COUNT]; /* includes noise that looked like a sync word */
static bool working[RADIO_COUNT];
static SemaphoreHandle_t publish_lock;

/* How long RF4 stops sweeping after each radio hears something, because
 * retuning makes noise. A car's tires transmit within seconds of each other.
 * There are many water meters, so a long pause for those would leave RF4 no
 * time to sweep. */
static const int64_t quiet_us[RADIO_COUNT] = {
    [RF1] = 30 * 1000 * 1000, [RF2] = 30 * 1000 * 1000, [RF3] = 2 * 1000 * 1000};
static _Atomic int64_t quiet_until[RADIO_COUNT];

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

/* Sensors repeat each message, and several radios can hear it; publish it once. */
static bool is_repeat(const event_t *e)
{
    static struct {
        event_t event;
        int64_t at;
    } recent[8];
    static int next;

    int64_t now = esp_timer_get_time();
    for (int i = 0; i < 8; i++) {
        const event_t *o = &recent[i].event;
        if (o->protocol == e->protocol && !strcmp(o->id, e->id) && !strcmp(o->fields, e->fields) &&
            now - recent[i].at < REPEAT_WINDOW_US) {
            return true;
        }
    }
    recent[next].event = *e;
    recent[next].at = now;
    next = (next + 1) % 8;
    return false;
}

/* The start of every message: who, when and where. */
static int begin_json(char *json, size_t size, int radio, uint32_t freq)
{
    static uint32_t sequence;
    char observed[32] = "null";
    if (network_time_valid()) {
        time_t now = time(NULL);
        struct tm utc;
        gmtime_r(&now, &utc);
        strftime(observed, sizeof(observed), "\"%Y-%m-%dT%H:%M:%SZ\"", &utc);
    }
    return snprintf(json, size,
                    "{\"schema\":1,\"event_id\":\"%s-boot%" PRIu32 "-%" PRIu32 "\",\"observed_at\":%s,"
                    "\"uptime_ms\":%lld,\"radio_id\":\"%s\",\"frequency_hz\":%" PRIu32 ",",
                    network_gateway_id(), boot_count, ++sequence, observed,
                    (long long)(esp_timer_get_time() / 1000), radios[radio].id, freq);
}

static void publish(const char *topic, const char *json)
{
    if (!network_publish(topic, json)) {
        ESP_LOGW(TAG, "not published: queue full or MQTT not started");
    }
}

static void on_event(int radio, const event_t *e, const int *dbm)
{
    ESP_LOGI(TAG, "%s heard %s %s %s", radios[radio].id, e->protocol, e->id, e->fields);
    quiet_until[radio] = esp_timer_get_time() + quiet_us[radio];
    if (!networked) {
        return;
    }
    xSemaphoreTake(publish_lock, portMAX_DELAY);
    if (!is_repeat(e)) {
        char topic[64], json[576], rssi[24] = "";
        if (dbm) {
            snprintf(rssi, sizeof(rssi), "\"rssi_dbm\":%d,", *dbm);
        }
        snprintf(topic, sizeof(topic), "devices/%s/%s/event", e->protocol, e->id);
        int n = begin_json(json, sizeof(json), radio, radio == RF4 ? sweep_freq_hz() : freq_hz[radio]);
        snprintf(json + n, sizeof(json) - n, "\"protocol\":\"%s\",\"device_id\":\"%s\",%s\"fields\":%s}",
                 e->protocol, e->id, rssi, e->fields);
        publish(topic, json);
    }
    xSemaphoreGive(publish_lock);
}

static void on_reading(int radio, const reading_t *r)
{
    event_t e = {.protocol = r->protocol};
    char humidity[32] = "";
    if (r->humidity >= 0) {
        snprintf(humidity, sizeof(humidity), ",\"humidity_pct\":%d", r->humidity);
    }
    snprintf(e.id, sizeof(e.id), "%d", r->id);
    snprintf(e.fields, sizeof(e.fields), "{\"channel\":%d,\"battery_ok\":%s,\"temperature_c\":%.1f%s}",
             r->channel, r->battery_ok ? "true" : "false", r->temperature_c, humidity);
    on_event(radio, &e, NULL);
}

static void on_activity(const activity_t *a)
{
    ESP_LOGI(TAG, "%s found %.1f MHz %d dBm %d ms edges=%" PRIu32, radios[RF4].id, a->freq_hz / 1e6,
             a->rssi_dbm, a->duration_ms, a->edges);
    if (!networked) {
        return;
    }
    char json[320];
    xSemaphoreTake(publish_lock, portMAX_DELAY);
    int n = begin_json(json, sizeof(json), RF4, a->freq_hz);
    snprintf(json + n, sizeof(json) - n, "\"rssi_dbm\":%d,\"duration_ms\":%d,\"edges\":%" PRIu32 "}",
             a->rssi_dbm, a->duration_ms, a->edges);
    publish("radios/rf4/activity", json);
    xSemaphoreGive(publish_lock);
}

static void check_packets(int radio, const cc1101_format_t *format, bool (*decode)(const uint8_t *, event_t *))
{
    uint8_t data[CC1101_MAX_PACKET];
    bool got;
    int dbm;
    if (!working[radio] || cc1101_read_packet(&radios[radio], data, format->length, &got, &dbm) != ESP_OK ||
        !got) {
        return;
    }
    packets[radio]++;
    event_t e;
    if (decode(data, &e)) {
        on_event(radio, &e, &dbm);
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
        err = i == RF1   ? cc1101_start_packet_rx(&radios[i], freq_hz[i], &bmw)
              : i == RF2 ? cc1101_start_packet_rx(&radios[i], freq_hz[i], &ford)
              : i == RF3 ? cc1101_start_packet_rx(&radios[i], freq_hz[i], &r900)
                         : cc1101_start_ook_rx(&radios[i], freq_hz[i]);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "%s not available: %s", radios[i].id, esp_err_to_name(err));
        return false;
    }
    ESP_LOGI(TAG, "%s receiving at %" PRIu32 " Hz (version=0x%02x gdo2=%s)", radios[i].id,
             freq_hz[i], p.version, p.gdo2_ok ? "ok" : "FAIL");
    return true;
}

static uint32_t rf4_edges(void)
{
    return capture_stats(RF4).edges;
}

static void log_stats(void)
{
    sweep_stats_t w = sweep_stats();
    int dbm[RADIO_COUNT] = {0};
    for (int i = RF1; i <= RF3; i++) {
        if (working[i]) {
            cc1101_read_rssi(&radios[i], &dbm[i]);
        }
    }
    ESP_LOGI(TAG, "rf1 rssi=%d packets=%" PRIu32 ", rf2 rssi=%d packets=%" PRIu32 ", rf3 rssi=%d packets=%" PRIu32,
             dbm[RF1], packets[RF1], dbm[RF2], packets[RF2], dbm[RF3], packets[RF3]);
    ESP_LOGI(TAG, "rf4 sweeps=%" PRIu32 " found=%" PRIu32 " rejected=%" PRIu32 " errors=%" PRIu32 " dropped=%" PRIu32, w.sweeps,
             w.found, w.rejected, w.errors, capture_stats(RF4).dropped);
}

/* Retuning RF4 makes noise that drowns out weak signals. Sensors repeat each
 * message, so regular pauses let some copies through. */
#define SWEEP_US (100 * 1000)
#define PAUSE_US (150 * 1000)

static bool sweep_allowed(int64_t now)
{
    for (int i = 0; i < RADIO_COUNT; i++) {
        if (now < quiet_until[i]) {
            return false;
        }
    }
    return true;
}

/* The only task that talks to the radios once they are running. */
static void radio_task(void *arg)
{
    (void)arg;
    int64_t now = esp_timer_get_time(), next_stats = now, cycle = now;
    while (true) {
        for (int i = 0; i < 10 && now - cycle < SWEEP_US && sweep_allowed(now); i++) {
            activity_t a;
            if (working[RF4] && sweep_step(&radios[RF4], rf4_edges, &a)) {
                on_activity(&a);
            }
            now = esp_timer_get_time();
        }
        check_packets(RF1, &bmw, bmw_tpms_decode);
        check_packets(RF2, &ford, ford_tpms_decode);
        check_packets(RF3, &r900, r900_decode);
        if (now >= next_stats) {
            log_stats();
            next_stats += 10 * 1000 * 1000;
        }
        vTaskDelay(1); /* sweeping never blocks, so let other tasks run */
        now = esp_timer_get_time();
        if (now - cycle >= SWEEP_US + PAUSE_US) {
            cycle = now;
        }
    }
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

    publish_lock = xSemaphoreCreateMutex();

    gpio_num_t pins[RADIO_COUNT];
    for (int i = 0; i < RADIO_COUNT; i++) {
        working[i] = start_radio(i);
        /* The others deliver packets over SPI, not pulses on a pin. */
        pins[i] = working[i] && i == RF4 ? radios[i].gdo0 : GPIO_NUM_NC;
    }
    ESP_ERROR_CHECK(capture_start(pins, RADIO_COUNT, on_reading));
    xTaskCreate(radio_task, "radio", 6144, NULL, 2, NULL);
}
