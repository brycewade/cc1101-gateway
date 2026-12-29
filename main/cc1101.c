#include "cc1101.h"

#include "esp_check.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define PIN_SCK  GPIO_NUM_12
#define PIN_MOSI GPIO_NUM_11
#define PIN_MISO GPIO_NUM_13

/* SPI is clocked in software because MISO on the prototype wiring needs about
 * 50 us to rise, slower than the SPI peripheral can go. Only reads need the
 * slow clock: MOSI and SCK are fast. */
#define READ_HALF_CLOCK_US  100
#define WRITE_HALF_CLOCK_US 1

#define SO_READY_TIMEOUT_US 5000

#define READ_SINGLE 0x80
#define READ_STATUS 0xC0 /* status registers need the burst bit */

#define REG_IOCFG2  0x00
#define REG_IOCFG1  0x01
#define REG_IOCFG0  0x02
#define REG_SYNC1   0x04
#define REG_FREQ2   0x0D
#define REG_FREQ1   0x0E
#define REG_FREQ0   0x0F
#define REG_PARTNUM 0x30
#define REG_VERSION 0x31
#define REG_RSSI    0x34
#define REG_MARCSTATE 0x35

#define XTAL_HZ      26000000
#define MARCSTATE_RX 0x0D

/* The transmit strobes (SFSTXON 0x31, STX 0x35) are deliberately not defined. */
#define STROBE_SRES 0x30
#define STROBE_SRX  0x34

#define GDO_HIGH_Z     0x2E
#define GDO_DRIVE_LOW  0x2F
#define GDO_DRIVE_HIGH 0x6F

static const char *TAG = "cc1101";

/* With CSn low, SO low means the crystal is running and SPI is usable. */
static esp_err_t wait_so_low(void)
{
    int64_t deadline = esp_timer_get_time() + SO_READY_TIMEOUT_US;
    while (gpio_get_level(PIN_MISO)) {
        if (esp_timer_get_time() > deadline) {
            return ESP_ERR_TIMEOUT;
        }
    }
    return ESP_OK;
}

static esp_err_t select_radio(cc1101_t *r)
{
    gpio_set_level(r->cs, 0);
    esp_err_t err = wait_so_low();
    if (err != ESP_OK) {
        gpio_set_level(r->cs, 1);
    }
    return err;
}

static uint8_t clock_byte(uint8_t out, uint32_t half_us)
{
    uint8_t in = 0;
    for (int bit = 7; bit >= 0; bit--) {
        gpio_set_level(PIN_MOSI, (out >> bit) & 1);
        esp_rom_delay_us(half_us);
        gpio_set_level(PIN_SCK, 1);
        in = in << 1 | gpio_get_level(PIN_MISO);
        esp_rom_delay_us(half_us);
        gpio_set_level(PIN_SCK, 0);
    }
    return in;
}

static esp_err_t strobe(cc1101_t *r, uint8_t command)
{
    ESP_RETURN_ON_ERROR(select_radio(r), TAG, "%s not ready", r->id);
    clock_byte(command, WRITE_HALF_CLOCK_US);
    gpio_set_level(r->cs, 1);
    return ESP_OK;
}

static esp_err_t transfer(cc1101_t *r, uint8_t header, uint8_t value, uint8_t *in)
{
    ESP_RETURN_ON_ERROR(select_radio(r), TAG, "%s not ready", r->id);
    clock_byte(header, WRITE_HALF_CLOCK_US);
    if (in) {
        *in = clock_byte(value, READ_HALF_CLOCK_US);
    } else {
        clock_byte(value, WRITE_HALF_CLOCK_US);
    }
    gpio_set_level(r->cs, 1);
    return ESP_OK;
}

static esp_err_t write_reg(cc1101_t *r, uint8_t reg, uint8_t value)
{
    return transfer(r, reg, value, NULL);
}

static esp_err_t read_reg(cc1101_t *r, uint8_t reg, uint8_t *value)
{
    return transfer(r, reg | READ_SINGLE, 0, value);
}

static esp_err_t read_status(cc1101_t *r, uint8_t reg, uint8_t *value)
{
    return transfer(r, reg | READ_STATUS, 0, value);
}

/* Manual power-on reset sequence, datasheet section 19.1.2. */
static esp_err_t reset(cc1101_t *r)
{
    gpio_set_level(r->cs, 0);
    esp_rom_delay_us(10);
    gpio_set_level(r->cs, 1);
    esp_rom_delay_us(50);
    ESP_RETURN_ON_ERROR(strobe(r, STROBE_SRES), TAG, "%s reset", r->id);
    esp_rom_delay_us(1000);
    return ESP_OK;
}

static esp_err_t check_readback(cc1101_t *r)
{
    static const uint8_t patterns[] = {0xA5, 0x5A};
    uint8_t original;
    ESP_RETURN_ON_ERROR(read_reg(r, REG_SYNC1, &original), TAG, "read");

    esp_err_t result = ESP_OK;
    for (int i = 0; i < 2; i++) {
        uint8_t got;
        ESP_RETURN_ON_ERROR(write_reg(r, REG_SYNC1, patterns[i]), TAG, "write");
        ESP_RETURN_ON_ERROR(read_reg(r, REG_SYNC1, &got), TAG, "read");
        if (got != patterns[i]) {
            ESP_LOGE(TAG, "%s wrote 0x%02x, read 0x%02x", r->id, patterns[i], got);
            result = ESP_ERR_INVALID_RESPONSE;
        }
    }
    ESP_RETURN_ON_ERROR(write_reg(r, REG_SYNC1, original), TAG, "restore");
    return result;
}

/* Has the radio drive the pin both ways and checks that the ESP32 sees it. */
static esp_err_t check_gdo(cc1101_t *r, uint8_t iocfg, gpio_num_t pin, bool *ok)
{
    ESP_RETURN_ON_ERROR(write_reg(r, iocfg, GDO_DRIVE_LOW), TAG, "gdo low");
    esp_rom_delay_us(10);
    int low = gpio_get_level(pin);
    ESP_RETURN_ON_ERROR(write_reg(r, iocfg, GDO_DRIVE_HIGH), TAG, "gdo high");
    esp_rom_delay_us(10);
    int high = gpio_get_level(pin);
    *ok = (low == 0 && high == 1);
    return write_reg(r, iocfg, GDO_HIGH_Z);
}

esp_err_t cc1101_bus_init(cc1101_t *radios, int count)
{
    for (int i = 0; i < count; i++) {
        gpio_set_level(radios[i].cs, 1);
        gpio_config_t cs = {
            .pin_bit_mask = 1ULL << radios[i].cs,
            .mode = GPIO_MODE_OUTPUT,
        };
        ESP_RETURN_ON_ERROR(gpio_config(&cs), TAG, "cs gpio");
        gpio_config_t gdo = {
            .pin_bit_mask = (1ULL << radios[i].gdo0) | (1ULL << radios[i].gdo2),
            .mode = GPIO_MODE_INPUT,
            .pull_down_en = GPIO_PULLDOWN_ENABLE,
        };
        ESP_RETURN_ON_ERROR(gpio_config(&gdo), TAG, "gdo gpio");
    }

    gpio_set_level(PIN_SCK, 0);
    gpio_config_t out = {
        .pin_bit_mask = (1ULL << PIN_SCK) | (1ULL << PIN_MOSI),
        .mode = GPIO_MODE_OUTPUT,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&out), TAG, "sck/mosi gpio");
    /* The pull-up keeps SO high when no radio drives it, so a missing radio
     * times out. */
    gpio_config_t miso = {
        .pin_bit_mask = 1ULL << PIN_MISO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    return gpio_config(&miso);
}

esp_err_t cc1101_probe(cc1101_t *r, cc1101_probe_t *out)
{
    esp_err_t err = reset(r);
    if (err != ESP_OK) {
        return err;
    }
    ESP_RETURN_ON_ERROR(write_reg(r, REG_IOCFG1, GDO_HIGH_Z), TAG, "iocfg1");
    ESP_RETURN_ON_ERROR(read_status(r, REG_PARTNUM, &out->partnum), TAG, "partnum");
    ESP_RETURN_ON_ERROR(read_status(r, REG_VERSION, &out->version), TAG, "version");
    ESP_RETURN_ON_ERROR(check_readback(r), TAG, "%s readback", r->id);
    ESP_RETURN_ON_ERROR(check_gdo(r, REG_IOCFG0, r->gdo0, &out->gdo0_ok), TAG, "gdo0");
    return check_gdo(r, REG_IOCFG2, r->gdo2, &out->gdo2_ok);
}

esp_err_t cc1101_start_ook_rx(cc1101_t *r, uint32_t freq_hz)
{
    uint32_t freq = ((uint64_t)freq_hz << 16) / XTAL_HZ;
    /* Raw OOK receive, 325 kHz bandwidth, 10 kbps data filter. The AGC, front
     * end and test values are TI's recommendations for OOK at this bandwidth. */
    const uint8_t regs[][2] = {
        {REG_IOCFG2, 0x0E},                 /* GDO2: carrier sense */
        {REG_IOCFG0, 0x0D},                 /* GDO0: demodulated data */
        {0x03, 0x47},                       /* FIFOTHR: ADC retention, BW <= 325 kHz */
        {0x08, 0x32},                       /* PKTCTRL0: asynchronous serial */
        {0x0B, 0x06},                       /* FSCTRL1: IF frequency */
        {REG_FREQ2, freq >> 16},
        {REG_FREQ1, freq >> 8},
        {REG_FREQ0, freq},
        {0x10, 0x58},                       /* MDMCFG4: bandwidth, rate exponent */
        {0x11, 0x93},                       /* MDMCFG3: rate mantissa */
        {0x12, 0x30},                       /* MDMCFG2: ASK/OOK, no sync word */
        {0x18, 0x18},                       /* MCSM0: calibrate on entering RX */
        {0x1B, 0x07}, {0x1C, 0x00}, {0x1D, 0x91}, /* AGCCTRL2..0 */
        {0x21, 0xB6},                       /* FREND1 */
        {0x23, 0xE9}, {0x24, 0x2A}, {0x25, 0x00}, {0x26, 0x1F}, /* FSCAL3..0 */
        {0x2C, 0x81}, {0x2D, 0x35}, {0x2E, 0x09}, /* TEST2..0 */
    };
    for (size_t i = 0; i < sizeof(regs) / sizeof(regs[0]); i++) {
        uint8_t got;
        ESP_RETURN_ON_ERROR(write_reg(r, regs[i][0], regs[i][1]), TAG, "write");
        ESP_RETURN_ON_ERROR(read_reg(r, regs[i][0], &got), TAG, "read");
        ESP_RETURN_ON_FALSE(got == regs[i][1], ESP_ERR_INVALID_RESPONSE, TAG,
                            "%s register 0x%02x is 0x%02x, wanted 0x%02x", r->id, regs[i][0], got,
                            regs[i][1]);
    }
    ESP_RETURN_ON_ERROR(strobe(r, STROBE_SRX), TAG, "srx");
    vTaskDelay(pdMS_TO_TICKS(20));

    uint8_t marc;
    ESP_RETURN_ON_ERROR(read_status(r, REG_MARCSTATE, &marc), TAG, "marcstate");
    ESP_RETURN_ON_FALSE((marc & 0x1F) == MARCSTATE_RX, ESP_FAIL, TAG, "%s is in state 0x%02x", r->id,
                        marc);
    return ESP_OK;
}

esp_err_t cc1101_read_rssi(cc1101_t *r, int *dbm)
{
    uint8_t raw;
    ESP_RETURN_ON_ERROR(read_status(r, REG_RSSI, &raw), TAG, "rssi");
    *dbm = (int8_t)raw / 2 - 74;
    return ESP_OK;
}
