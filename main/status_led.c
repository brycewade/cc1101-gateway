#include "status_led.h"

#include <stdatomic.h>

#include "esp_check.h"
#include "esp_timer.h"
#include "led_strip.h"

#define POLL_US     (50 * 1000)
#define BLINK_POLLS 10

/* DevKitC-1 v1.0 has the LED on GPIO48 and v1.1 on GPIO38. Neither pin is
 * used for anything else here, so drive both. */
static const int led_pins[] = {48, 38};
#define LED_COUNT 2

static const uint8_t colors[][3] = {
    [LED_BOOT] = {20, 20, 20},
    [LED_WIFI] = {0, 0, 50},
    [LED_TIME] = {40, 25, 0},
    [LED_MQTT] = {40, 0, 40},
    [LED_ONLINE] = {0, 40, 0},
    [LED_CONFIG_ERROR] = {50, 0, 0},
};

static const char *TAG = "led";
static led_strip_handle_t strips[LED_COUNT];
static atomic_int current = LED_BOOT;

static void show(const uint8_t *rgb)
{
    for (int i = 0; i < LED_COUNT; i++) {
        led_strip_set_pixel(strips[i], 0, rgb[0], rgb[1], rgb[2]);
        led_strip_refresh(strips[i]);
    }
}

/* The only code that touches the LED, so callers can be in any task. */
static void poll(void *arg)
{
    static int shown = LED_BOOT;
    static int ticks;
    static const uint8_t off[3];
    (void)arg;

    int stage = atomic_load(&current);
    if (stage != shown) {
        shown = stage;
        ticks = 0;
        show(colors[stage]);
    } else if (stage == LED_CONFIG_ERROR && ++ticks % BLINK_POLLS == 0) {
        show((ticks / BLINK_POLLS) % 2 ? off : colors[stage]);
    }
}

esp_err_t status_led_init(void)
{
    for (int i = 0; i < LED_COUNT; i++) {
        led_strip_config_t strip = {
            .strip_gpio_num = led_pins[i],
            .max_leds = 1,
            .led_model = LED_MODEL_WS2812,
            .color_component_format = LED_STRIP_COLOR_COMPONENT_FMT_GRB,
        };
        led_strip_rmt_config_t rmt = {.resolution_hz = 10 * 1000 * 1000};
        ESP_RETURN_ON_ERROR(led_strip_new_rmt_device(&strip, &rmt, &strips[i]), TAG, "led init");
    }
    show(colors[LED_BOOT]);

    esp_timer_handle_t timer;
    esp_timer_create_args_t args = {.callback = poll, .name = "led"};
    ESP_RETURN_ON_ERROR(esp_timer_create(&args, &timer), TAG, "timer");
    return esp_timer_start_periodic(timer, POLL_US);
}

void status_led_set(led_stage_t stage)
{
    atomic_store(&current, stage);
}
