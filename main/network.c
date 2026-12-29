#include "network.h"

#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "esp_check.h"
#include "esp_event.h"
#include "esp_netif_sntp.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/task.h"
#include "mqtt_client.h"
#include "nvs_flash.h"
#include "status_led.h"

#define CONFIG_PARTITION "config"
#define TOPIC_PREFIX     "home/rf/"
#define OUTBOX_LIMIT     (32 * 1024)
#define RETRY_MIN_MS     1000
#define RETRY_MAX_MS     60000

#define HAVE_IP   BIT0
#define HAVE_TIME BIT1
#define HAVE_MQTT BIT2

static const char *TAG = "network";

static struct {
    char *gateway_id;
    char *ssid;
    char *password;
    char *ntp;
    char *broker;
    char *ca;
    char *cert;
    char *key;
} cfg;

static EventGroupHandle_t state;
static esp_timer_handle_t wifi_retry;
static uint32_t retry_ms = RETRY_MIN_MS;
static char status_topic[96];
static _Atomic(esp_mqtt_client_handle_t) mqtt_client;

static void update_state(EventBits_t set, EventBits_t clear)
{
    xEventGroupClearBits(state, clear);
    xEventGroupSetBits(state, set);
    EventBits_t s = xEventGroupGetBits(state);
    status_led_set(!(s & HAVE_IP)     ? LED_WIFI
                   : !(s & HAVE_TIME) ? LED_TIME
                   : !(s & HAVE_MQTT) ? LED_MQTT
                                      : LED_ONLINE);
}

static esp_err_t load_str(nvs_handle_t nvs, const char *name, char **out)
{
    size_t len = 0;
    ESP_RETURN_ON_ERROR(nvs_get_str(nvs, name, NULL, &len), TAG, "setting '%s'", name);
    *out = malloc(len);
    ESP_RETURN_ON_FALSE(*out, ESP_ERR_NO_MEM, TAG, "out of memory");
    return nvs_get_str(nvs, name, *out, &len);
}

static esp_err_t load_config(void)
{
    const struct {
        const char *name;
        char **out;
    } items[] = {
        {"gateway_id", &cfg.gateway_id}, {"ssid", &cfg.ssid},     {"password", &cfg.password},
        {"ntp", &cfg.ntp},               {"broker", &cfg.broker}, {"ca", &cfg.ca},
        {"cert", &cfg.cert},             {"key", &cfg.key},
    };

    ESP_RETURN_ON_ERROR(nvs_flash_init_partition(CONFIG_PARTITION), TAG, "config partition");
    nvs_handle_t nvs;
    ESP_RETURN_ON_ERROR(nvs_open_from_partition(CONFIG_PARTITION, "gateway", NVS_READONLY, &nvs),
                        TAG, "not provisioned");
    esp_err_t err = ESP_OK;
    for (size_t i = 0; err == ESP_OK && i < sizeof(items) / sizeof(items[0]); i++) {
        err = load_str(nvs, items[i].name, items[i].out);
    }
    nvs_close(nvs);
    ESP_RETURN_ON_ERROR(err, TAG, "incomplete settings");
    ESP_RETURN_ON_FALSE(strncmp(cfg.broker, "mqtts://", 8) == 0, ESP_ERR_INVALID_ARG, TAG,
                        "broker must use mqtts://");
    return ESP_OK;
}

static void wifi_retry_cb(void *arg)
{
    (void)arg;
    esp_wifi_connect();
}

static void on_wifi(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;
    (void)base;
    if (id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (id == WIFI_EVENT_STA_DISCONNECTED) {
        const wifi_event_sta_disconnected_t *e = data;
        uint32_t delay = retry_ms + esp_random() % (retry_ms / 2);
        ESP_LOGW(TAG, "wifi disconnected (reason %d), retry in %lu ms", e->reason,
                 (unsigned long)delay);
        retry_ms = retry_ms * 2 > RETRY_MAX_MS ? RETRY_MAX_MS : retry_ms * 2;
        update_state(0, HAVE_IP);
        esp_timer_stop(wifi_retry); /* fails harmlessly if it is not running */
        esp_timer_start_once(wifi_retry, (uint64_t)delay * 1000);
    }
}

static void on_ip(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;
    (void)base;
    if (id == IP_EVENT_STA_GOT_IP) {
        const ip_event_got_ip_t *e = data;
        ESP_LOGI(TAG, "got IP " IPSTR, IP2STR(&e->ip_info.ip));
        retry_ms = RETRY_MIN_MS;
        update_state(HAVE_IP, 0);
    } else if (id == IP_EVENT_STA_LOST_IP) {
        update_state(0, HAVE_IP);
    }
}

static void log_mqtt_error(const esp_mqtt_error_codes_t *e)
{
    if (e->error_type == MQTT_ERROR_TYPE_CONNECTION_REFUSED) {
        ESP_LOGE(TAG, "broker refused the connection (code %d)", e->connect_return_code);
    } else if (e->esp_tls_cert_verify_flags) {
        ESP_LOGE(TAG, "broker certificate rejected (flags 0x%x)", e->esp_tls_cert_verify_flags);
    } else if (e->esp_tls_stack_err) {
        ESP_LOGE(TAG, "TLS failed (mbedtls -0x%x)", -e->esp_tls_stack_err);
    } else {
        ESP_LOGE(TAG, "broker unreachable (esp_tls 0x%x, errno %d)", e->esp_tls_last_esp_err,
                 e->esp_transport_sock_errno);
    }
}

static void on_mqtt(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;
    (void)base;
    esp_mqtt_event_handle_t e = data;
    if (id == MQTT_EVENT_CONNECTED) {
        ESP_LOGI(TAG, "mqtt connected");
        esp_mqtt_client_publish(e->client, status_topic, "online", 0, 1, true);
        update_state(HAVE_MQTT, 0);
    } else if (id == MQTT_EVENT_DISCONNECTED) {
        ESP_LOGW(TAG, "mqtt disconnected");
        update_state(0, HAVE_MQTT);
    } else if (id == MQTT_EVENT_ERROR) {
        log_mqtt_error(e->error_handle);
    }
}

static esp_err_t start_mqtt(void)
{
    snprintf(status_topic, sizeof(status_topic), TOPIC_PREFIX "%s/status", cfg.gateway_id);
    esp_mqtt_client_config_t mqtt = {
        .broker.address.uri = cfg.broker,
        .broker.verification.certificate = cfg.ca,
        .credentials.client_id = cfg.gateway_id,
        .credentials.authentication.certificate = cfg.cert,
        .credentials.authentication.key = cfg.key,
        .outbox.limit = OUTBOX_LIMIT,
        .session.last_will = {.topic = status_topic, .msg = "offline", .qos = 1, .retain = true},
    };
    esp_mqtt_client_handle_t client = esp_mqtt_client_init(&mqtt);
    ESP_RETURN_ON_FALSE(client, ESP_FAIL, TAG, "mqtt init");
    ESP_RETURN_ON_ERROR(esp_mqtt_client_register_event(client, MQTT_EVENT_ANY, on_mqtt, NULL), TAG,
                        "mqtt events");
    ESP_RETURN_ON_ERROR(esp_mqtt_client_start(client), TAG, "mqtt start");
    mqtt_client = client;
    return ESP_OK;
}

/* TLS needs a valid clock, so MQTT starts only after the first time sync. */
static void bring_up(void *arg)
{
    (void)arg;
    xEventGroupWaitBits(state, HAVE_IP, false, true, portMAX_DELAY);

    esp_sntp_config_t sntp = ESP_NETIF_SNTP_DEFAULT_CONFIG(cfg.ntp);
    ESP_ERROR_CHECK(esp_netif_sntp_init(&sntp));
    while (esp_netif_sntp_sync_wait(pdMS_TO_TICKS(15000)) != ESP_OK) {
        ESP_LOGW(TAG, "no time from %s yet", cfg.ntp);
    }
    ESP_LOGI(TAG, "time synced, unix time %lld", (long long)time(NULL));
    update_state(HAVE_TIME, 0);

    ESP_ERROR_CHECK(start_mqtt());
    vTaskDelete(NULL);
}

esp_err_t network_start(void)
{
    ESP_RETURN_ON_ERROR(load_config(), TAG, "load settings");

    wifi_config_t wifi = {0};
    ESP_RETURN_ON_FALSE(strlen(cfg.ssid) <= sizeof(wifi.sta.ssid) &&
                            strlen(cfg.password) <= sizeof(wifi.sta.password),
                        ESP_ERR_INVALID_SIZE, TAG, "SSID or password too long");
    memcpy(wifi.sta.ssid, cfg.ssid, strlen(cfg.ssid));
    memcpy(wifi.sta.password, cfg.password, strlen(cfg.password));
    wifi.sta.threshold.authmode = cfg.password[0] ? WIFI_AUTH_WPA2_PSK : WIFI_AUTH_OPEN;

    state = xEventGroupCreate();
    esp_timer_create_args_t retry = {.callback = wifi_retry_cb, .name = "wifi_retry"};
    ESP_ERROR_CHECK(esp_timer_create(&retry, &wifi_retry));

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_t *netif = esp_netif_create_default_wifi_sta();
    ESP_ERROR_CHECK(esp_netif_set_hostname(netif, cfg.gateway_id));

    wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&init));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, on_wifi, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, ESP_EVENT_ANY_ID, on_ip, NULL));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi));

    update_state(0, 0);
    xTaskCreate(bring_up, "bring_up", 4096, NULL, 5, NULL);
    return esp_wifi_start();
}

bool network_time_valid(void)
{
    return state && (xEventGroupGetBits(state) & HAVE_TIME);
}

bool network_publish(const char *subtopic, const char *json)
{
    esp_mqtt_client_handle_t client = mqtt_client;
    if (!client) {
        return false;
    }
    char topic[128];
    snprintf(topic, sizeof(topic), TOPIC_PREFIX "%s/%s", cfg.gateway_id, subtopic);
    return esp_mqtt_client_enqueue(client, topic, json, 0, 1, false, true) >= 0;
}

const char *network_gateway_id(void)
{
    return cfg.gateway_id;
}
