#include "cc1101.h"

#include "driver/spi_master.h"
#include "esp_check.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define PIN_SCK  GPIO_NUM_12
#define PIN_MOSI GPIO_NUM_11
#define PIN_MISO GPIO_NUM_13

#define SPI_CLOCK_HZ (1 * 1000 * 1000)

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

static spi_device_handle_t spi;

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

/* Sends one or two bytes. in, if set, receives the byte clocked in with the second. */
static esp_err_t transfer(cc1101_t *r, uint8_t header, uint8_t value, int len, uint8_t *in)
{
    spi_transaction_t t = {
        .flags = SPI_TRANS_USE_TXDATA | SPI_TRANS_USE_RXDATA,
        .length = 8 * len,
        .tx_data = {header, value},
    };
    ESP_RETURN_ON_ERROR(select_radio(r), TAG, "%s not ready", r->id);
    esp_err_t err = spi_device_polling_transmit(spi, &t);
    gpio_set_level(r->cs, 1);
    if (err == ESP_OK && in) {
        *in = t.rx_data[1];
    }
    return err;
}

static esp_err_t strobe(cc1101_t *r, uint8_t command)
{
    return transfer(r, command, 0, 1, NULL);
}

static esp_err_t write_reg(cc1101_t *r, uint8_t reg, uint8_t value)
{
    return transfer(r, reg, value, 2, NULL);
}

static esp_err_t read_reg(cc1101_t *r, uint8_t reg, uint8_t *value)
{
    return transfer(r, reg | READ_SINGLE, 0, 2, value);
}

static esp_err_t read_status(cc1101_t *r, uint8_t reg, uint8_t *value)
{
    return transfer(r, reg | READ_STATUS, 0, 2, value);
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

    const spi_bus_config_t bus = {
        .sclk_io_num = PIN_SCK,
        .mosi_io_num = PIN_MOSI,
        .miso_io_num = PIN_MISO,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
    };
    ESP_RETURN_ON_ERROR(spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_DISABLED), TAG, "spi bus");
    /* Chip select is driven by hand: SO must go low before the first clock. */
    const spi_device_interface_config_t dev = {
        .clock_speed_hz = SPI_CLOCK_HZ,
        .mode = 0,
        .spics_io_num = -1,
        .queue_size = 1,
    };
    ESP_RETURN_ON_ERROR(spi_bus_add_device(SPI2_HOST, &dev, &spi), TAG, "spi device");
    /* The pull-up keeps SO high when no radio drives it, so a missing radio
     * times out. */
    return gpio_set_pull_mode(PIN_MISO, GPIO_PULLUP_ONLY);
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
    /* Raw OOK receive, 203 kHz bandwidth, 5 kbps data filter. The AGC, front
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
        {0x10, 0x87},                       /* MDMCFG4: bandwidth, rate exponent */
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
