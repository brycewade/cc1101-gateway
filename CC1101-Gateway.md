# Four-radio ESP32-S3 MQTT gateway

## Brief for Claude

Build receive-only firmware for an ESP32-S3 DevKitC-1 N16R8 with four CC1101 transceivers on one SPI bus. Listen concurrently for digital telemetry, decode supported protocols locally, and publish observations to the home MQTT broker. Preserve enough information about unknown bursts to help develop decoders later. Never transmit on the CC1101s.

Start by inspecting the repository and existing toolchain. For a new project, prefer ESP-IDF with C/C++, FreeRTOS, ESP-MQTT and a CC1101 driver that supports four independent instances. Document the tested toolchain, dependencies, build, USB flashing, provisioning and serial diagnostics. Implement in testable stages. Hardware tests require the actual board. Report which tests ran and which remain.

**Fixed requirements** include the pin assignments below, three assigned bands, a configurable fourth receiver, configurable Wi-Fi credentials, DHCP, time synchronization and MQTT with client certificate authentication. Radio profiles, topic names and framework choices below are proposals. Use USB flashing for v1. Leave room in the partition plan for a future OTA slot if practical. No OTA service in v1.

## Wiring contract

Use GPIO numbers, not header positions. All four modules share 3.3 V, ground and the three SPI signals. Each has a dedicated active-low chip select and two dedicated GPIO inputs. The passive ESP-01 adapters only break out the 2×4 headers.

| CC1101 pin | Signal | RF1 | RF2 | RF3 | RF4 |
|---|---|---|---|---|---|
| 1 | GND | GND | GND | GND | GND |
| 2 | VCC | 3V3 | 3V3 | 3V3 | 3V3 |
| 3 | GDO0 | GPIO4 | GPIO5 | GPIO6 | GPIO17 |
| 4 | CSn | GPIO10 | GPIO9 | GPIO8 | GPIO7 |
| 5 | SCK | GPIO12 | GPIO12 | GPIO12 | GPIO12 |
| 6 | MOSI / SI | GPIO11 | GPIO11 | GPIO11 | GPIO11 |
| 7 | MISO / SO / GDO1 | GPIO13 | GPIO13 | GPIO13 | GPIO13 |
| 8 | GDO2 | GPIO14 | GPIO15 | GPIO16 | GPIO18 |

### Adapter check before power

The following **provisional** top view assumes pin 1 at upper left, TXD at upper left on the adapter, and straight-through traces. The physical orientation and traces have not been verified. With power disconnected and the radio removed, check all eight paths with a continuity meter and confirm pin 1 on the module. Correct this table if needed. Wire by CC1101 signal.

| Left adapter marking | Left socket | Right socket | Right adapter marking |
|---|---|---|---|
| TXD | 1 GND | 2 VCC | GND |
| CHIPD | 3 GDO0 | 4 CSn | GP2 |
| RST | 5 SCK | 6 MOSI | GP0 |
| VCC | 7 MISO | 8 GDO2 | RXD |

**Do not wire power by the ESP-01 labels.** Under this assumption the pad marked GND would carry 3.3 V and VCC would carry MISO. Use 3.3 V logic and supply only.

**Remove any capacitor from the adapters.** Some ESP01Breakout V1.0 boards have one fitted between their VCC and GND pins, next to the VCC pin. In this wiring it sits between MISO and 3.3 V and slows MISO so much that SPI fails above about 10 kHz. Adapters that otherwise look the same may differ, so check each one.

Recommended hardware checks, not confirmed installed components:

- Fit one 10 kΩ pull-up from each CSn to 3.3 V unless already present. No external pulls required on SCK or MOSI. A single shared 47 kΩ MISO pull-up is optional.
- Keep wires short. Check local bypass capacitors, supply stability with Wi-Fi active, and module/antenna suitability for each band.

## Receiver plan

| Radio | Band | Starting experiment |
|---|---|---|
| RF1 | 315 MHz | Start at 315.000 MHz. Target Ford TPMS. Compare with existing rtl_433 Ford captures. |
| RF2 | 433 MHz | Start at 433.920 MHz with OOK pulse capture. Identify local sensors with an SDR. |
| RF3 | 915 MHz | Start at 915.000 MHz for exploration. Use SDR observations to choose the actual channel and modulation for local meter or weather telemetry. |
| RF4 | TBD | Keep disabled by default until configured. Test 868.300 MHz for curiosity or use a second 902–928 MHz channel/profile. |

For the 900 MHz slots, try a second 900 MHz profile first if the hardware supports it. The owner has previously seen Neptune R900 and SCMplus traffic on an RTL-SDR. A second radio can stay on a different frequency or demodulation setting while RF3 stays locked to its target. Treat these as research candidates. Their reception and decoding on CC1101 are unproven. The Ambient WS-2902 is another candidate pending a reference capture. Keep 868 MHz available as an experiment.

A CC1101 demodulates one configured channel at a time. It cannot stream wideband I/Q like an RTL-SDR. A center frequency alone does not define a decoder. Wideband, frequency-hopping or incompatible signals may be missed. Scanning creates gaps. Never claim full-band coverage. Validate the actual module matching network and antenna before changing bands.

Store a separate profile per radio with enabled flag, center frequency in Hz, modulation, RX bandwidth, data rate, FSK deviation where applicable, capture mode, GDO assignments and decoder list. Validate settings and log effective values. Use independent per-radio state. Avoid global driver settings that silently retune another receiver.

## Firmware design

1. Drive all CSn high before initializing SPI. Start at 1 MHz, mode 0. Serialize bus transactions. Select only one device, wait for SO low with a timeout per TI's reset/access procedure, and release CSn on every exit path. Keep IOCFG1.GDO1_CFG at 0x2E so deselected radios release MISO. Probe PARTNUM and VERSION and verify a writable configuration register by readback and restore. PARTNUM zero alone is not a failure. Isolate failed devices and continue with working radios.
2. Configure each enabled device for continuous RX. For known framed signals use the packet FIFO where compatible. For pulse protocols route demodulated data to GDO0 and evaluate ESP32-S3 RMT RX for parallel timing capture. Use GDO2 for profile-specific events such as carrier sense or sync. Test available capture channels and throughput on the chosen SDK. Keep interrupt handlers short. Queue events for workers and recover RX after overflow.
3. Decode independently of networking. Port or reuse suitable rtl_433 decoders after checking license and platform compatibility. Start with one protocol backed by recorded positive and negative fixtures. Validate length, framing and available integrity checks. Distinguish unknown bursts from invalid frames. Never invent decoded values. Suppress immediate repeats using a short configurable window keyed by protocol, device and payload.
4. Use bounded queues between capture, decode and publishing. Keep listening during outages. Discard low-priority raw diagnostics first and count losses. Cap memory and retry rates. Make raw publishing opt-in, size-limited and rate-limited. No persistent offline spool required for v1.

## Connectivity and credentials

- Provision SSID and password over local USB serial and persist in NVS. Support changing or clearing them without rebuilding firmware. Avoid echoing passwords. Use Wi-Fi station mode with DHCP and DNS. Retry with bounded exponential backoff and jitter.
- Start SNTP after acquiring an IP address. Use configurable servers, sync periodically and keep system time in UTC. Start RF capture independently. Before first sync, retain monotonic capture time and mark wall time unavailable. Never label queued data with the reconnect time as its observation time.
- Connect to the MQTT broker over TLS at **`mqtts://<broker-host>:8883`**.
- Require a valid clock before TLS. Authenticate with the board's client certificate and matching private key. Verify the server chain against the appropriate CA trust anchor and verify its DNS hostname. The owner has certificates available. Document how to provision the certificate chain, key and trust anchor locally. Use placeholders in examples. Keep secrets out of source control, logs, test fixtures and chat. Prefer encrypted storage for deployment. Never bypass certificate validation or fall back to plaintext.
- Use a stable unique MQTT client ID per board. Reconnect after network loss, publish online status on every successful connection and register an offline Last Will. Expose actionable error categories over serial without secrets.

## Proposed MQTT contract

Configurable prefix `home/rf`, example gateway ID `gateway01`. Use stable device IDs and keep radio number in the payload so retuning RF4 does not break subscribers. Confirm broker ACLs and topic conventions before deployment.

| Topic under home/rf/gateway01/ | QoS | Retain | Content |
|---|---|---|---|
| status | 1 | Yes | Plain text online or offline, including Last Will |
| health | 0 | No | Every 60 s, uptime, Wi-Fi RSSI, time sync, queue drops and per-radio counters/errors |
| devices/{protocol}/{device_id}/event | 1 | No | Valid decoded JSON observations |
| radios/{radio_id}/unknown | 0 | No | Optional bounded pulse durations or bytes with encoding and profile metadata |

Example topic `home/rf/gateway01/devices/ford_tpms/0123abcd/event`. Illustrative payload only:

```json
{
  "schema": 1,
  "event_id": "gateway01-boot42-107",
  "observed_at": "2026-12-28T12:00:00Z",
  "uptime_ms": 128900,
  "radio_id": "rf1",
  "frequency_hz": 315000000,
  "protocol": "ford_tpms",
  "device_id": "0123abcd",
  "rssi_dbm": -71,
  "fields": {"pressure_psi": 31.25, "temperature_c": 14.0}
}
```

Use string IDs to preserve leading zeros. Generate an event ID unique across restarts and reuse it on retries. QoS 1 can deliver duplicates. Allow null observed_at before sync and omit unavailable measurements. Keep RF RSSI separate from Wi-Fi RSSI.

## Bring-up and acceptance

- [ ] Verify adapter continuity, power polarity and inactive CSn levels. Probe radios individually, then with all four installed. Confirm changing one profile does not change another.
- [ ] Demonstrate DHCP, SNTP, credential changes and persistence across reboot. Confirm a trusted client connects and invalid credentials or wrong server identity fail closed.
- [ ] Replay a known-good capture and a corrupted frame in host tests. Compare at least one live decoded observation against rtl_433. Use the SDR to distinguish quiet channels from capture failures.
- [ ] Verify overlapping receptions on different radios, stable memory usage, overflow recovery and useful counters. Exercise RF4 with a temporary profile before returning it to TBD.
- [ ] Subscribe to the proposed topic tree. Verify JSON, Last Will, reconnect, bounded queue behavior and continued capture during Wi-Fi and broker outages. Run an overnight soak test.
- [ ] Deliver firmware, example configuration without secrets, provisioning instructions, test results and a list of confirmed versus experimental decoders.

## Engineering references

- [TI CC1101 data sheet](https://www.ti.com/lit/ds/symlink/cc1101.pdf) for SPI timing, GDO mapping, modem settings and FIFO handling.
- [ESP-MQTT documentation](https://docs.espressif.com/projects/esp-mqtt/en/latest/esp32/index.html) for transport, mutual TLS and Last Will.
- [rtl_433](https://github.com/merbanan/rtl_433) for reference decoders and comparison captures.
