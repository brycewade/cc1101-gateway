#include "sweep.h"

#include "esp_rom_sys.h"
#include "esp_timer.h"

#define STEP_HZ       200000 /* the receiver is 203 kHz wide */
#define THRESHOLD_DB  10
#define CONFIRM_READS 4
#define LEARN_SWEEPS  20 /* before the usual levels can be trusted */
#define MAX_DWELL_US  500000
#define QUIET_US      30000 /* longer than the gaps inside a message */

/* License-free US bands, avoiding the cellular ones between. */
static const struct {
    uint16_t from_mhz, to_mhz;
} bands[] = {{310, 320}, {344, 346}, {389, 391}, {417, 419}, {430, 440}, {902, 928}};
#define BAND_COUNT ((int)(sizeof(bands) / sizeof(bands[0])))
#define MAX_CHANNELS 300

static float usual_dbm[MAX_CHANNELS];
static int band, offset, channel;
static volatile uint32_t tuned_hz;
static sweep_stats_t stats;

uint32_t sweep_freq_hz(void)
{
    return tuned_hz;
}

sweep_stats_t sweep_stats(void)
{
    return stats;
}

static bool tune(cc1101_t *radio, uint32_t freq_hz)
{
    tuned_hz = freq_hz;
    if (cc1101_tune(radio, freq_hz) != ESP_OK) {
        stats.errors++;
        return false;
    }
    return true;
}

static float average_dbm(cc1101_t *radio)
{
    int sum = 0;
    for (int i = 0; i < CONFIRM_READS; i++) {
        int dbm = -128;
        cc1101_read_rssi(radio, &dbm);
        sum += dbm;
        esp_rom_delay_us(250);
    }
    return (float)sum / CONFIRM_READS;
}

static void dwell(cc1101_t *radio, float threshold, uint32_t (*edges)(void), activity_t *out)
{
    uint32_t first_edge = edges();
    int64_t start = esp_timer_get_time(), last_heard = start, now = start;
    out->rssi_dbm = -128;
    while (now - start < MAX_DWELL_US && now - last_heard < QUIET_US) {
        int dbm = -128;
        cc1101_read_rssi(radio, &dbm);
        now = esp_timer_get_time();
        if (dbm >= threshold) {
            last_heard = now;
        }
        if (dbm > out->rssi_dbm) {
            out->rssi_dbm = dbm;
        }
        esp_rom_delay_us(200);
    }
    out->freq_hz = tuned_hz;
    out->duration_ms = (last_heard - start) / 1000;
    out->edges = edges() - first_edge;
}

bool sweep_step(cc1101_t *radio, uint32_t (*edges)(void), activity_t *out)
{
    uint32_t freq = bands[band].from_mhz * 1000000 + offset * STEP_HZ;
    uint32_t end = bands[band].to_mhz * 1000000;
    int ch = channel;
    bool found = false;

    int dbm;
    if (tune(radio, freq) && cc1101_read_rssi(radio, &dbm) == ESP_OK) {
        float threshold = usual_dbm[ch] + THRESHOLD_DB;
        if (stats.sweeps == 0) {
            usual_dbm[ch] = dbm;
        } else {
            usual_dbm[ch] += (dbm - usual_dbm[ch]) / 16;
        }
        float level;
        if (stats.sweeps >= LEARN_SWEEPS && dbm >= threshold &&
            (level = average_dbm(radio)) >= threshold) {
            /* A strong signal shows up early, on the channel below its own. */
            if (freq + STEP_HZ < end && tune(radio, freq + STEP_HZ) && average_dbm(radio) < level) {
                tune(radio, freq);
            }
            dwell(radio, threshold, edges, out);
            /* The reading sometimes sticks high until the next retune, so a
             * signal that never ended must still be there after one. */
            bool stuck = out->duration_ms >= MAX_DWELL_US / 1000 - 10 &&
                         tune(radio, tuned_hz) && average_dbm(radio) < threshold;
            found = out->duration_ms > 0 && !stuck;
            stats.found += found;
            stats.rejected += !found;
        }
    }

    offset++;
    channel++;
    if (freq + STEP_HZ >= end) {
        offset = 0;
        if (++band == BAND_COUNT) {
            band = channel = 0;
            stats.sweeps++;
        }
    }
    return found;
}
