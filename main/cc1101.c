#include "cc1101.h"

#include <string.h>

#include "driver/spi_master.h"
#include "esp_check.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"

#define PIN_SCK  GPIO_NUM_12
#define PIN_MOSI GPIO_NUM_11
#define PIN_MISO GPIO_NUM_13

#define SPI_CLOCK_HZ (4 * 1000 * 1000)
/* The radios pick up the edges on the SPI wires. The weakest drive lowers that
 * noise by about 10 dB. */
#define SPI_DRIVE    GPIO_DRIVE_CAP_0

#define SO_READY_TIMEOUT_US 5000
#define RX_START_US         850 /* calibration takes about 0.8 ms */
#define RX_TIMEOUT_US       5000
#define RSSI_SETTLE_US      500

#define READ_SINGLE 0x80
#define READ_STATUS 0xC0 /* status registers need the burst bit */
#define READ_BURST  0xC0
#define WRITE_BURST 0x40

#define REG_IOCFG2  0x00
#define REG_IOCFG1  0x01
#define REG_IOCFG0  0x02
#define REG_SYNC1   0x04
#define REG_SYNC0   0x05
#define REG_FREQ2   0x0D
#define REG_FSCAL2  0x24
#define REG_TEST0   0x2E
#define REG_PARTNUM 0x30
#define REG_VERSION 0x31
#define REG_RSSI    0x34
#define REG_MARCSTATE 0x35
#define REG_RXBYTES 0x3B
#define REG_FIFO    0x3F

#define RXBYTES_OVERFLOW 0x80

#define XTAL_HZ      26000000
#define MARCSTATE_RX 0x0D

/* The transmit strobes (SFSTXON 0x31, STX 0x35) are deliberately not defined. */
#define STROBE_SRES 0x30
#define STROBE_SRX  0x34
#define STROBE_SIDLE 0x36
#define STROBE_SFRX 0x3A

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
        gpio_set_drive_capability(radios[i].cs, SPI_DRIVE);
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
    gpio_set_drive_capability(PIN_SCK, SPI_DRIVE);
    gpio_set_drive_capability(PIN_MOSI, SPI_DRIVE);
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

static int to_dbm(uint8_t raw)
{
    return (int8_t)raw / 2 - 74;
}

static esp_err_t write_verified(cc1101_t *r, const uint8_t (*regs)[2], size_t count)
{
    for (size_t i = 0; i < count; i++) {
        uint8_t got;
        ESP_RETURN_ON_ERROR(write_reg(r, regs[i][0], regs[i][1]), TAG, "write");
        ESP_RETURN_ON_ERROR(read_reg(r, regs[i][0], &got), TAG, "read");
        ESP_RETURN_ON_FALSE(got == regs[i][1], ESP_ERR_INVALID_RESPONSE, TAG,
                            "%s register 0x%02x is 0x%02x, wanted 0x%02x", r->id, regs[i][0], got,
                            regs[i][1]);
    }
    return ESP_OK;
}

static esp_err_t enter_rx(cc1101_t *r)
{
    ESP_RETURN_ON_ERROR(strobe(r, STROBE_SRX), TAG, "srx");
    esp_rom_delay_us(RX_START_US); /* rather than polling: SPI traffic is noise */
    int64_t deadline = esp_timer_get_time() + RX_TIMEOUT_US;
    uint8_t marc;
    do {
        ESP_RETURN_ON_ERROR(read_status(r, REG_MARCSTATE, &marc), TAG, "marcstate");
        if ((marc & 0x1F) == MARCSTATE_RX) {
            return ESP_OK;
        }
    } while (esp_timer_get_time() < deadline);
    ESP_LOGE(TAG, "%s is in state 0x%02x", r->id, marc);
    return ESP_ERR_TIMEOUT;
}

/* The radio must be idle. */
static esp_err_t set_frequency(cc1101_t *r, uint32_t freq_hz)
{
    uint32_t freq = ((uint64_t)freq_hz << 16) / XTAL_HZ;
    /* The lower part of each band needs the VCO selection calibration. */
    bool low = freq_hz < 322880000 || (freq_hz > 348000000 && freq_hz < 430500000) ||
               (freq_hz > 464000000 && freq_hz < 861000000);
    /* One burst for all three registers, to keep SPI traffic down. */
    spi_transaction_t t = {
        .flags = SPI_TRANS_USE_TXDATA | SPI_TRANS_USE_RXDATA,
        .length = 32,
        .tx_data = {REG_FREQ2 | WRITE_BURST, freq >> 16, freq >> 8, freq},
    };
    ESP_RETURN_ON_ERROR(select_radio(r), TAG, "%s not ready", r->id);
    esp_err_t err = spi_device_polling_transmit(spi, &t);
    gpio_set_level(r->cs, 1);
    ESP_RETURN_ON_ERROR(err, TAG, "frequency");
    uint8_t test0 = low ? 0x0B : 0x09;
    if (r->test0 == test0) {
        return ESP_OK;
    }
    r->test0 = test0;
    ESP_RETURN_ON_ERROR(write_reg(r, REG_FSCAL2, 0x2A), TAG, "fscal2");
    return write_reg(r, REG_TEST0, test0);
}

esp_err_t cc1101_start_ook_rx(cc1101_t *r, uint32_t freq_hz)
{
    /* Raw OOK receive, 203 kHz bandwidth, 5 kbps data filter. The AGC, front
     * end and test values are TI's recommendations for OOK at this bandwidth. */
    static const uint8_t regs[][2] = {
        {REG_IOCFG2, 0x0E},                 /* GDO2: carrier sense */
        {REG_IOCFG0, 0x0D},                 /* GDO0: demodulated data */
        {0x03, 0x47},                       /* FIFOTHR: ADC retention, BW <= 325 kHz */
        {0x08, 0x32},                       /* PKTCTRL0: asynchronous serial */
        {0x0B, 0x06},                       /* FSCTRL1: IF frequency */
        {0x10, 0x87},                       /* MDMCFG4: bandwidth, rate exponent */
        {0x11, 0x93},                       /* MDMCFG3: rate mantissa */
        {0x12, 0x30},                       /* MDMCFG2: ASK/OOK, no sync word */
        {0x18, 0x18},                       /* MCSM0: calibrate on entering RX */
        {0x1B, 0x07}, {0x1C, 0x00}, {0x1D, 0x91}, /* AGCCTRL2..0 */
        {0x21, 0xB6},                       /* FREND1 */
        {0x23, 0xE9}, {0x25, 0x00}, {0x26, 0x1F}, /* FSCAL3, 1, 0 */
        {0x2C, 0x81}, {0x2D, 0x35},         /* TEST2, 1 */
    };
    ESP_RETURN_ON_ERROR(write_verified(r, regs, sizeof(regs) / sizeof(regs[0])), TAG, "config");
    ESP_RETURN_ON_ERROR(set_frequency(r, freq_hz), TAG, "frequency");
    return enter_rx(r);
}

esp_err_t cc1101_start_packet_rx(cc1101_t *r, uint32_t freq_hz, const cc1101_format_t *format)
{
    bool ook = format->deviation == 0;
    const uint8_t regs[][2] = {
        {REG_IOCFG2, 0x01},                 /* GDO2: a packet is waiting */
        {0x03, 0x47},                       /* FIFOTHR: ADC retention, BW <= 325 kHz */
        {REG_SYNC1, format->sync >> 8}, {REG_SYNC0, format->sync & 0xFF},
        {0x06, format->length},             /* PKTLEN */
        {0x07, 0x04},                       /* PKTCTRL1: append signal strength */
        {0x08, 0x00},                       /* PKTCTRL0: fixed length, no CRC */
        {0x0B, 0x08},                       /* FSCTRL1: IF frequency */
        {0x10, 0x50 | format->rate_exponent}, /* MDMCFG4: 325 kHz */
        {0x11, format->rate_mantissa},      /* MDMCFG3 */
        {0x12, ook ? 0x32 : 0x02},          /* MDMCFG2: modulation, all 16 sync bits */
        {0x15, format->deviation},          /* DEVIATN */
        {0x17, 0x3C},                       /* MCSM1: stay in RX after a packet */
        {0x18, 0x18},                       /* MCSM0: calibrate on entering RX */
        {0x19, ook ? 0x14 : 0x16},          /* FOCCFG: no frequency correction for OOK */
        {0x1A, 0x6C},                       /* BSCFG */
        {0x1B, ook ? 0x07 : 0x43}, {0x1C, ook ? 0x00 : 0x40}, {0x1D, 0x91}, /* AGCCTRL2..0 */
        {0x21, 0xB6},                       /* FREND1 */
        {0x23, 0xE9}, {0x25, 0x00}, {0x26, 0x1F}, /* FSCAL3, 1, 0 */
        {0x2C, 0x81}, {0x2D, 0x35},         /* TEST2, 1 */
    };
    ESP_RETURN_ON_ERROR(write_verified(r, regs, sizeof(regs) / sizeof(regs[0])), TAG, "config");
    ESP_RETURN_ON_ERROR(set_frequency(r, freq_hz), TAG, "frequency");
    return enter_rx(r);
}

esp_err_t cc1101_read_packet(cc1101_t *r, uint8_t *data, uint8_t length, bool *got, int *dbm)
{
    *got = false;
    if (!gpio_get_level(r->gdo2)) {
        return ESP_OK;
    }
    ESP_RETURN_ON_FALSE(length <= CC1101_MAX_PACKET, ESP_ERR_INVALID_SIZE, TAG, "length");
    /* The count can be misread while it changes, so read until two agree. */
    uint8_t count, again;
    ESP_RETURN_ON_ERROR(read_status(r, REG_RXBYTES, &again), TAG, "rxbytes");
    do {
        count = again;
        ESP_RETURN_ON_ERROR(read_status(r, REG_RXBYTES, &again), TAG, "rxbytes");
    } while (again != count);

    if ((count & ~RXBYTES_OVERFLOW) < length + 2) {
        if (!(count & RXBYTES_OVERFLOW)) {
            return ESP_OK;
        }
        /* The whole packets before the overflow have been read: start again. */
        ESP_RETURN_ON_ERROR(strobe(r, STROBE_SFRX), TAG, "sfrx");
        return enter_rx(r);
    }
    /* Header, packet, then two status bytes of which the first is the RSSI. */
    uint8_t tx[CC1101_MAX_PACKET + 3] = {REG_FIFO | READ_BURST};
    uint8_t rx[CC1101_MAX_PACKET + 3];
    spi_transaction_t t = {.length = 8 * (length + 3), .tx_buffer = tx, .rx_buffer = rx};
    ESP_RETURN_ON_ERROR(select_radio(r), TAG, "%s not ready", r->id);
    esp_err_t err = spi_device_polling_transmit(spi, &t);
    gpio_set_level(r->cs, 1);
    ESP_RETURN_ON_ERROR(err, TAG, "fifo");
    memcpy(data, rx + 1, length);
    *dbm = to_dbm(rx[length + 1]);
    *got = true;
    return ESP_OK;
}

esp_err_t cc1101_tune(cc1101_t *r, uint32_t freq_hz)
{
    ESP_RETURN_ON_ERROR(strobe(r, STROBE_SIDLE), TAG, "sidle");
    ESP_RETURN_ON_ERROR(set_frequency(r, freq_hz), TAG, "frequency");
    ESP_RETURN_ON_ERROR(enter_rx(r), TAG, "rx");
    esp_rom_delay_us(RSSI_SETTLE_US);
    return ESP_OK;
}

esp_err_t cc1101_read_rssi(cc1101_t *r, int *dbm)
{
    uint8_t raw;
    ESP_RETURN_ON_ERROR(read_status(r, REG_RSSI, &raw), TAG, "rssi");
    *dbm = to_dbm(raw);
    return ESP_OK;
}
