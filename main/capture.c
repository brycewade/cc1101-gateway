#include "capture.h"

#include <stdatomic.h>

#include "esp_check.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define MAX_RADIOS   4
#define RING_SIZE    8192 /* power of two */
#define MAX_PULSE_US 0x7fffffff

static const char *TAG = "capture";

typedef struct {
    gpio_num_t pin;
    int level;
    int64_t since_us;
    /* Bit 31 is the level, the rest is how long it lasted. */
    uint32_t ring[RING_SIZE];
    atomic_uint head;
    atomic_uint tail;
    uint32_t dropped;
    decoder_t decoder;
} channel_t;

static channel_t channels[MAX_RADIOS];
static int channel_count;
static capture_cb_t callback;
static TaskHandle_t starter;

static void on_edge(void *arg)
{
    channel_t *c = arg;
    int64_t now = esp_timer_get_time();
    int level = gpio_get_level(c->pin);
    if (level == c->level) {
        return; /* a glitch that ended before we could read it */
    }
    int64_t lasted = now - c->since_us;
    unsigned head = atomic_load_explicit(&c->head, memory_order_relaxed);
    if (head - atomic_load_explicit(&c->tail, memory_order_acquire) < RING_SIZE) {
        c->ring[head % RING_SIZE] =
            (uint32_t)c->level << 31 | (uint32_t)(lasted > MAX_PULSE_US ? MAX_PULSE_US : lasted);
        atomic_store_explicit(&c->head, head + 1, memory_order_release);
    } else {
        c->dropped++;
    }
    c->level = level;
    c->since_us = now;
}

static void capture_task(void *arg)
{
    (void)arg;
    /* Installed here so the interrupts run on this core, away from Wi-Fi. */
    ESP_ERROR_CHECK(gpio_install_isr_service(0));
    for (int i = 0; i < channel_count; i++) {
        channel_t *c = &channels[i];
        if (c->pin == GPIO_NUM_NC) {
            continue;
        }
        c->since_us = esp_timer_get_time();
        ESP_ERROR_CHECK(gpio_set_intr_type(c->pin, GPIO_INTR_ANYEDGE));
        ESP_ERROR_CHECK(gpio_isr_handler_add(c->pin, on_edge, c));
    }
    xTaskNotifyGive(starter);

    while (true) {
        for (int i = 0; i < channel_count; i++) {
            channel_t *c = &channels[i];
            unsigned tail = atomic_load_explicit(&c->tail, memory_order_relaxed);
            unsigned head = atomic_load_explicit(&c->head, memory_order_acquire);
            while (tail != head) {
                uint32_t pulse = c->ring[tail % RING_SIZE];
                atomic_store_explicit(&c->tail, ++tail, memory_order_release);
                reading_t reading;
                if (decoder_feed(&c->decoder, pulse >> 31, pulse & MAX_PULSE_US, &reading)) {
                    callback(i, &reading);
                }
            }
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

esp_err_t capture_start(const gpio_num_t *data_pins, int count, capture_cb_t cb)
{
    ESP_RETURN_ON_FALSE(count <= MAX_RADIOS, ESP_ERR_INVALID_ARG, TAG, "too many radios");
    channel_count = count;
    callback = cb;
    for (int i = 0; i < count; i++) {
        channels[i].pin = data_pins[i];
    }
    starter = xTaskGetCurrentTaskHandle();
    ESP_RETURN_ON_FALSE(xTaskCreatePinnedToCore(capture_task, "capture", 6144, NULL, 6, NULL, 1),
                        ESP_ERR_NO_MEM, TAG, "task");
    ulTaskNotifyTake(true, portMAX_DELAY);
    return ESP_OK;
}

capture_stats_t capture_stats(int radio)
{
    const channel_t *c = &channels[radio];
    return (capture_stats_t){
        .edges = atomic_load(&c->head),
        .dropped = c->dropped,
        .acurite_errors = c->decoder.acurite.errors,
        .lacrosse_errors = c->decoder.lacrosse.errors,
    };
}
