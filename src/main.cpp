#include <Arduino.h>
#include <algorithm>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <Preferences.h>
#include <esp_system.h>
#include <DHT.h>
#include <driver/i2s.h>
#include <math.h>

#include "config.h"
#include "root_ca.h"
#include "secrets.h"

// Shared by sendAmbientAlert and sendHeartbeat - holds the CA cert so every HTTPS request
// validates api.labrisa.com.ar's certificate against Let's Encrypt's root, rather than each
// call constructing (and needing to reconfigure) its own client.
WiFiClientSecure secureClient;

// INMP441 I2S MEMS microphone (VDD, GND, SD, SCK, WS, L/R - L/R tied to GND on the module, so
// it sends the left channel). Unlike the analog MAX9814 it replaced, it has no automatic gain
// control and a fixed, datasheet-specified sensitivity (-26 dBFS for a 94 dB SPL tone), so the
// RMS of its (A-weighted) samples converts straight to an approximate sound level in dBA - see
// readSoundLevel(). It's digital, so it also doesn't pick up the ADC noise WiFi causes.
// GPIO35 is input-only, which is fine for SD (data into the ESP32); SCK and WS are clocks the
// ESP32 drives, so they need output-capable pins.
const int MIC_SD_PIN = 35;
const int MIC_SCK_PIN = 32;
const int MIC_WS_PIN = 33;
const i2s_port_t MIC_I2S_PORT = I2S_NUM_0;
const int MIC_SAMPLE_RATE = 16000;

// 4-pin MQ-7 (carbon monoxide) breakout module (VCC, GND, AO, DO). DO is left unconnected -
// only the raw analog signal is used. Powered from 5V, with AO reaching the pin through the main
// board's 10k/20k divider (2/3 scale). This breakout runs its heater continuously with no
// firmware control, so unlike a datasheet-correct duty-cycled reading, this is a relative CO
// trend rather than a calibrated ppm value.
const int CO_SENSOR_PIN = 39; // ADC1 (VN), input-only

// 4-pin MQ-2 (smoke/combustible gas) breakout module (VCC, GND, AO, DO) - same shape as the
// MQ-7 breakout: DO unconnected, 5V through the same kind of divider, heater runs continuously
// on-board, no firmware heater control.
const int SMOKE_SENSOR_PIN = 34; // ADC1, input-only

// 3-pin DHT22 module (VCC, DATA, GND) - digital, not analog, so it doesn't need an ADC pin.
// 3-pin breakouts include the required pull-up resistor on DATA on-board.
const int DHT_PIN = 27; // general-purpose digital pin, avoids strapping/flash pins
DHT dht(DHT_PIN, DHT22);

// Active buzzer (2-3 pin module with its own oscillator) - simple HIGH/LOW drive, no tone()/PWM
// needed. Only sounds during a declared emergency (see updateBuzzer()), not for every alert.
const int BUZZER_PIN = 26; // general-purpose digital output, avoids strapping/flash pins

const unsigned long SAMPLE_INTERVAL_MS = 100;
unsigned long lastSampleAt = 0;
unsigned long bootAt = 0;
// The DHT22 needs this long after power-up before its first read succeeds.
const unsigned long DHT_STARTUP_MS = 2000;
void primeReadings(); // defined after the sensors' read functions, further down
void readDht();

// The least audio one readSoundLevel() call measures - several cycles even of a low-pitched
// sound (~100Hz -> 10ms/cycle). Normally a call measures more: everything since the previous
// call (~100ms at SAMPLE_INTERVAL_MS), so no audio between readings goes unmeasured.
const unsigned long SOUND_WINDOW_MS = 50;
const int SOUND_WINDOW_SAMPLES = MIC_SAMPLE_RATE * SOUND_WINDOW_MS / 1000;
// The I2S DMA ring has to hold the audio of a full SAMPLE_INTERVAL_MS (and some slack) between
// calls: 8 x 256 samples = 128ms at 16kHz.
const int MIC_DMA_BUF_COUNT = 8;
const int MIC_DMA_BUF_LEN = 256;

// INMP441 datasheet: a 94 dB SPL tone reads -26 dBFS, so SPL = dBFS + 120. Unit-to-unit
// tolerance is about +/-1 dB, so treat it as an approximate level - good for "how loud is the
// room", not a certified sound meter.
const double MIC_DBFS_TO_SPL = 94.0 + 26.0;
// The INMP441 sends 24-bit samples left-aligned in 32-bit slots.
const double MIC_FULL_SCALE = 8388608.0; // 2^23
// How far right to shift each 32-bit I2S slot to get the 24-bit sample.
const int MIC_SAMPLE_SHIFT = 8;

void setupMic() {
  i2s_config_t config = {};
  config.mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX);
  config.sample_rate = MIC_SAMPLE_RATE;
  config.bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT;
  config.channel_format = I2S_CHANNEL_FMT_ONLY_LEFT; // L/R tied to GND
  // STAND_MSB, though the INMP441 speaks standard I2S: with STAND_I2S the ESP32 latches the slot
  // one bit late - the sample's sign bit is lost (every reading doubled, +6 dB, and loud sounds
  // wrap around) and bit 0 picks up the next slot's first bit. Measured on the v1.4 board:
  // STAND_I2S fills bits 31..9 plus a stray bit 0, STAND_MSB exactly bits 31..8.
  config.communication_format = I2S_COMM_FORMAT_STAND_MSB;
  config.intr_alloc_flags = ESP_INTR_FLAG_LEVEL1;
  config.dma_buf_count = MIC_DMA_BUF_COUNT;
  config.dma_buf_len = MIC_DMA_BUF_LEN;

  i2s_pin_config_t pins = {};
  pins.mck_io_num = I2S_PIN_NO_CHANGE;
  pins.bck_io_num = MIC_SCK_PIN;
  pins.ws_io_num = MIC_WS_PIN;
  pins.data_out_num = I2S_PIN_NO_CHANGE;
  pins.data_in_num = MIC_SD_PIN;

  i2s_driver_install(MIC_I2S_PORT, &config, 0, NULL);
  i2s_set_pin(MIC_I2S_PORT, &pins);
  i2s_zero_dma_buffer(MIC_I2S_PORT);
}

// A-weighting, as two biquads at MIC_SAMPLE_RATE (bilinear transform of the standard analog
// curve's 20.6 Hz x2, 107.7 Hz and 737.9 Hz poles; its 12194 Hz poles sit above this sample
// rate's 8 kHz Nyquist and are left out). Within 0.2 dB of the standard up to 2 kHz, up to ~2.7 dB
// high near 8 kHz. Weighting is what keeps mains hum out of the reading: a phone charger or a
// laptop's USB lets 50/100 Hz ripple into the mic's supply, and measured unweighted that hum
// alone read ~85 dB in a quiet room. A-weighting cuts 50 Hz by 30 dB and 100 Hz by 19 dB - and
// dBA is the unit noise rules and complaints use anyway. Doubles: the 20.6 Hz poles sit so close
// to z=1 that float rounding would add noise of its own.
struct Biquad {
  double a1, a2;
  double z1, z2; // transposed direct form II state; b = {1, -2, 1} (two zeros at DC)
  double step(double x) {
    double y = x + z1;
    z1 = -2.0 * x - a1 * y + z2;
    z2 = x - a2 * y;
    return y;
  }
};
Biquad aWeightLow{-1.9838858883237187, 0.9839508044724976, 0, 0};
Biquad aWeightHigh{-1.7039158158188814, 0.7144648340466339, 0, 0};
const double A_WEIGHT_GAIN = 1.0577014160411642; // 0 dB at 1 kHz

double aWeight(double x) {
  return A_WEIGHT_GAIN * aWeightHigh.step(aWeightLow.step(x));
}

// Approximate A-weighted sound level (dBA) of the audio since the previous call - at least
// SOUND_WINDOW_MS of it, blocking for more if less has arrived. The filter runs over the
// continuous stream, so its state carries across calls; the zeros at DC also remove the
// INMP441's small DC offset. Then RMS -> dBFS -> dB with the mic's fixed sensitivity.
int readSoundLevel() {
  static int32_t samples[MIC_DMA_BUF_LEN];
  double sumOfSquares = 0;
  int count = 0;
  while (true) {
    size_t bytesRead = 0;
    TickType_t wait = count >= SOUND_WINDOW_SAMPLES ? 0 : pdMS_TO_TICKS(SOUND_WINDOW_MS * 2);
    i2s_read(MIC_I2S_PORT, samples, sizeof(samples), &bytesRead, wait);
    int n = bytesRead / sizeof(int32_t);
    for (int i = 0; i < n; i++) {
      double y = aWeight((double)(samples[i] >> MIC_SAMPLE_SHIFT));
      sumOfSquares += y * y;
    }
    count += n;
    if (n == 0 || (count >= SOUND_WINDOW_SAMPLES && bytesRead < sizeof(samples))) {
      break;
    }
  }
  if (count == 0) {
    return 0;
  }

  double rms = sqrt(sumOfSquares / count);
  if (rms < 1.0) {
    rms = 1.0; // floor avoids log10(0)
  }
  double dbfs = 20.0 * log10(rms / MIC_FULL_SCALE);
  return (int)lround(dbfs + MIC_DBFS_TO_SPL);
}

// Lets the filter settle on the mic's DC offset at boot, so the first readings aren't its
// start-up transient.
void settleMic() {
  unsigned long start = millis();
  while (millis() - start < 500) {
    readSoundLevel();
  }
}

// A reading (dBA) at or above this counts as "loud". Send "CALIBRATE" over Serial to
// re-measure this for the room the device is actually installed in (see runCalibration) - this
// fallback only applies on a fresh device or after NVS is erased. 70 dB is loud conversation or
// a TV turned up; a party with music typically runs 80+.
const int DEFAULT_LOUD_THRESHOLD = 70;
int loudThreshold = DEFAULT_LOUD_THRESHOLD;

// How long a CALIBRATE run samples for, and how the threshold is derived from it: the 99th
// percentile of the quiet-room readings (not the single highest one, so one stray spike during
// the run can't inflate it), plus CALIBRATION_MARGIN_DB.
const unsigned long CALIBRATION_DURATION_MS = 5000;
const int CALIBRATION_PERCENTILE = 99;
const int CALIBRATION_MARGIN_DB = 10;
// Enough room for every readSoundLevel() call CALIBRATION_DURATION_MS can fit.
const int CALIBRATION_MAX_READINGS = CALIBRATION_DURATION_MS / SOUND_WINDOW_MS + 1;

// Persists loudThreshold across power cycles (ESP32 NVS flash) so a
// calibration done once survives a reboot/power-off. The key changes whenever the reading's
// units do (MAX9814 peak-to-peak -> MAX9814 RMS -> INMP441 dB SPL -> INMP441 dBA), so a threshold calibrated
// for an old measurement is ignored instead of loaded as if it still meant the same thing.
Preferences preferences;
const char* PREFS_NAMESPACE = "ambient";
const char* PREFS_KEY_LOUD_THRESHOLD = "loudDbA";

// A sound only counts as loud after LOUD_SUSTAIN_SAMPLES consecutive readings at/above
// loudThreshold (~250ms at SAMPLE_INTERVAL_MS), so one noisy reading can't start an event.
// Once loud, it stays loud until a reading drops LOUD_RELEASE_DB below the threshold - the gap
// keeps a level hovering right at the threshold from counting as many separate events.
const int LOUD_SUSTAIN_SAMPLES = 3;
const int LOUD_RELEASE_DB = 3;

// A sound that stays loud continuously (music, a party) counts as another loud event every
// LOUD_REPEAT_MS - otherwise it would be a single event however long it lasted, and never reach
// the repeated-loud-noise rule below.
const unsigned long LOUD_REPEAT_MS = 5000;

// Repeated-loud-noise rule: alert when this many loud events happen within
// this time window.
const int REPEAT_COUNT = 5;
const unsigned long REPEAT_WINDOW_MS = 30000;

bool isLoud = false;
int loudSampleStreak = 0;
unsigned long lastLoudEventAt = 0;
unsigned long loudEventTimes[REPEAT_COUNT] = {0};
int loudEventIndex = 0;
int loudEventsRecorded = 0;

int lastAnalogValue = 0;
// Running total of every sound reading since the last heartbeat, so the heartbeat reports the
// average level over its whole interval rather than one arbitrary 50ms reading.
uint32_t soundLevelSum = 0;
uint32_t soundLevelCount = 0;
unsigned long lastHeartbeatAt = 0;
bool wifiWasConnected = false;

// ---- Offline log ----
// Anything the server should hear about but couldn't at the time - an alert raised while WiFi
// was down or the API unreachable, a WiFi outage, a restart or power cut - goes into a small
// queue in NVS (flash), so it survives reboots and power-offs and is sent once the device is
// back online. The server only knows when heartbeats stop; this tells it what happened meanwhile.
// Stored in its own namespace, apart from the calibration values.
const char* OFFLINE_NAMESPACE = "offline";
const size_t OFFLINE_QUEUE_MAX = 16;
// The API allows 20 ambient requests a minute per client, so a backlog is sent one entry every
// 4 seconds, leaving room for heartbeats. A failed send waits longer before trying again.
const unsigned long OFFLINE_SEND_SPACING_MS = 4000;
const unsigned long OFFLINE_RETRY_MS = 30000;
// The "sensor" name these events are reported under. Not a real sensor: the API accepts any
// name, and anything other than "sound" always notifies staff.
const char* CONNECTION_SENSOR = "conexion";
const int32_t NO_VALUE = INT32_MIN;  // level/threshold omitted from the JSON
// Continuous noise re-raises the sound alert every few seconds. Offline, repeats of the same
// alert within this long of the previous one are merged into one entry (with a count) instead of
// filling the queue, and a merge is written to flash at most once per OFFLINE_MERGE_SAVE_MS to
// spare it - a power cut can lose at most that last minute of repeat counting.
const uint32_t OFFLINE_MERGE_SEC = 5 * 60;
const unsigned long OFFLINE_MERGE_SAVE_MS = 60000;

struct OfflineEntry {
  char sensor[16];
  int32_t level;
  int32_t threshold;
  uint32_t bootCount;  // which power-on this happened in
  uint32_t uptimeSec;  // seconds after that power-on
  uint32_t lastSec;    // uptime of the latest merged repeat
  uint16_t repeats;    // merged repeats after the first
  char detail[176];    // UTF-8; every message written into it fits, so it's never cut mid-character
};

Preferences offlinePrefs;
OfflineEntry offlineQueue[OFFLINE_QUEUE_MAX];
size_t offlineCount = 0;
uint32_t offlineDropped = 0;  // oldest entries pushed out by a full queue, reported once drained
uint32_t bootCount = 0;
unsigned long lastOfflineSendAt = 0;
unsigned long offlineSendWaitMs = 0;
unsigned long lastOfflineSaveAt = 0;

// A reading at or above this counts as an elevated CO level. No datasheet-backed default
// exists for this specific uncalibrated breakout, so this is a rough placeholder only - run
// CALIBRATE_CO on the actual installed hardware before trusting alerts.
const int DEFAULT_CO_ALERT_THRESHOLD = 2500;
int coAlertThreshold = DEFAULT_CO_ALERT_THRESHOLD;

// How long a CALIBRATE_CO run samples for, and how much headroom it adds above the highest
// clean-air reading it saw during that window - same shape as the sound sensor's calibration,
// kept as its own constants since MQ-7's electrical range differs from the sound module's.
const unsigned long CO_CALIBRATION_DURATION_MS = 30000;
const int CO_CALIBRATION_MARGIN = 300;

const char* PREFS_KEY_CO_THRESHOLD = "coThresh";

int lastCoValue = 0;
unsigned long coHighSince = 0;   // 0 means "not currently above threshold"
unsigned long lastCoAlertAt = 0; // 0 means "never alerted yet"

// A reading at or above this counts as elevated smoke. Same caveat as CO: no datasheet-backed
// default for this uncalibrated breakout - run CALIBRATE_SMOKE on the actual hardware.
const int DEFAULT_SMOKE_ALERT_THRESHOLD = 2500;
int smokeAlertThreshold = DEFAULT_SMOKE_ALERT_THRESHOLD;

const unsigned long SMOKE_CALIBRATION_DURATION_MS = 30000;
const int SMOKE_CALIBRATION_MARGIN = 300;

const char* PREFS_KEY_SMOKE_THRESHOLD = "smokeThresh";

int lastSmokeValue = 0;
unsigned long smokeHighSince = 0; // 0 means "not currently above threshold"
bool wasSmokeAlerting = false;   // already alerted for the current sustained-high stretch
unsigned long lastSmokeAlertAt = 0; // 0 means "never alerted yet"

// Emergency tier (see checkSmokeEmergency/checkCoEmergency) - independent from the "since" state
// above, since crossing the normal alert threshold and crossing the (higher) emergency threshold
// are different events that don't necessarily start at the same moment.
unsigned long smokeEmergencyHighSince = 0; // 0 means "not currently above the emergency threshold"
bool smokeEmergencyActive = false;

unsigned long coEmergencyHighSince = 0; // 0 means "not currently above the emergency threshold"
bool coEmergencyActive = false;

// No alerting/calibration for these - passive reporting only. Kept at their last known-good
// value across a failed read (DHT22 occasionally times out or fails its checksum), rather than
// reporting a wrong/zero value.
int lastTemperature = 0;
int lastHumidity = 0;
unsigned long lastDhtSampleAt = 0;

unsigned long lastWifiRetryAt = 0;

constexpr size_t WIFI_NETWORK_COUNT = sizeof(WIFI_NETWORKS) / sizeof(WIFI_NETWORKS[0]);
static_assert(WIFI_NETWORK_COUNT > 0, "secrets.h must list at least one network in WIFI_NETWORKS");

// Index into WIFI_NETWORKS of the network currently being tried (or last connected to).
size_t currentWifiNetwork = 0;

// Set from the WiFi event task (see setup()): associated with the access point but possibly
// still waiting on DHCP. Lets connectWiFi()/maintainWiFi() give DHCP WIFI_DHCP_GRACE_MS instead
// of restarting the connection underneath it.
volatile bool wifiAssociated = false;
volatile unsigned long wifiAssociatedAt = 0;

bool waitingForDhcp(unsigned long now) {
  return wifiAssociated && now - wifiAssociatedAt < WIFI_DHCP_GRACE_MS;
}

void beginWiFi(size_t index) {
  currentWifiNetwork = index;
  Serial.print("Trying WiFi network \"");
  Serial.print(WIFI_NETWORKS[index].ssid);
  Serial.println("\"");
  WiFi.begin(WIFI_NETWORKS[index].ssid, WIFI_NETWORKS[index].password);
}

// At boot, tries each network in WIFI_NETWORKS in order (each with the full
// WIFI_CONNECT_TIMEOUT_MS) and stops at the first that connects. Blocking is fine here:
// nothing is being monitored yet.
void connectWiFi() {
  for (size_t i = 0; i < WIFI_NETWORK_COUNT; i++) {
    beginWiFi(i);

    unsigned long start = millis();
    while (WiFi.status() != WL_CONNECTED &&
           (millis() - start < WIFI_CONNECT_TIMEOUT_MS || waitingForDhcp(millis()))) {
      delay(250);
      Serial.print(".");
    }
    Serial.println();

    if (WiFi.status() == WL_CONNECTED) {
      break;
    }
    WiFi.disconnect();
  }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("WiFi connected to \"");
    Serial.print(WIFI_NETWORKS[currentWifiNetwork].ssid);
    Serial.print("\", IP: ");
    Serial.println(WiFi.localIP());
  } else {
    // Sensor sampling and local ALERT detection still work without WiFi -
    // maintainWiFi() (called from loop()) keeps retrying every
    // WIFI_RETRY_INTERVAL_MS, and sendAmbientAlert/sendHeartbeat just skip
    // their POST until it reconnects.
    Serial.println("WiFi connect timed out; will keep detecting locally and retry in the background.");
  }
}

// Called every loop() iteration. A no-op while connected; while disconnected (never connected
// at boot, or dropped later), retries every WIFI_RETRY_INTERVAL_MS instead of giving up -
// covers a router reboot, a temporary outage, etc. without needing a manual reset. Each retry
// moves on to the next network in WIFI_NETWORKS (wrapping around), so a device carried from the
// lab to the apartment finds the local network within a few retries. WiFi.begin() doesn't
// block, so sampling and the emergency buzzer keep running while it reconnects - which is why
// this rotates through the list instead of using WiFiMulti, whose scan blocks the loop.
void maintainWiFi() {
  if (WiFi.status() == WL_CONNECTED) {
    return;
  }

  unsigned long now = millis();
  if (now - lastWifiRetryAt < WIFI_RETRY_INTERVAL_MS || waitingForDhcp(now)) {
    return;
  }
  lastWifiRetryAt = now;

  Serial.println("WiFi not connected - retrying...");
  WiFi.disconnect();
  beginWiFi((currentWifiNetwork + 1) % WIFI_NETWORK_COUNT);
}

// Reads a CO/smoke threshold from NVS, falling back to the default if what's stored is outside
// (0, max] - see MAX_CO_ALERT_THRESHOLD in config.h.
int loadGasThreshold(const char* key, int defaultValue, int maxValue) {
  int stored = preferences.getInt(key, defaultValue);
  if (stored <= 0 || stored > maxValue) {
    Serial.print("Stored ");
    Serial.print(key);
    Serial.print(" out of range (");
    Serial.print(stored);
    Serial.println("), using the default.");
    return defaultValue;
  }
  return stored;
}

void beginOfflineLog();
void sendAmbientAlert(const String& sensor, int level, int threshold, const String& detail);
void sendConnectionEvent(const String& detail);
void noteWifiChange(bool connected);
void sendOfflineBacklog(unsigned long now);

void setup() {
  Serial.begin(115200);
  bootAt = millis();

  setupMic();
  settleMic();
  pinMode(CO_SENSOR_PIN, INPUT);
  pinMode(SMOKE_SENSOR_PIN, INPUT);
  dht.begin();

  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  secureClient.setCACert(ROOT_CA_ISRG_X1);

  preferences.begin(PREFS_NAMESPACE, false);
  loudThreshold = preferences.getInt(PREFS_KEY_LOUD_THRESHOLD, DEFAULT_LOUD_THRESHOLD);
  Serial.print("Loaded LOUD_THRESHOLD: ");
  Serial.println(loudThreshold);

  // Clamped on load as well as at calibration time - NVS lives in unencrypted flash, so a value
  // written there directly (bypassing the serial commands) must not lift the cap either.
  coAlertThreshold = loadGasThreshold(PREFS_KEY_CO_THRESHOLD, DEFAULT_CO_ALERT_THRESHOLD, MAX_CO_ALERT_THRESHOLD);
  Serial.print("Loaded CO_ALERT_THRESHOLD: ");
  Serial.println(coAlertThreshold);

  smokeAlertThreshold =
      loadGasThreshold(PREFS_KEY_SMOKE_THRESHOLD, DEFAULT_SMOKE_ALERT_THRESHOLD, MAX_SMOKE_ALERT_THRESHOLD);
  Serial.print("Loaded SMOKE_ALERT_THRESHOLD: ");
  Serial.println(smokeAlertThreshold);

  Serial.print("ambient-control firmware ");
  Serial.println(FIRMWARE_VERSION);
  Serial.println("millis,sound_dba");
  Serial.println("Send CALIBRATE <pin> over Serial (in a quiet room) to re-measure the sound threshold.");
  Serial.println("Send CALIBRATE_CO <pin> over Serial (in clean air) to re-measure the CO threshold.");
  Serial.println("Send CALIBRATE_SMOKE <pin> over Serial (in clean air) to re-measure the smoke threshold.");

  beginOfflineLog();

  // Before connecting: the first heartbeat goes out the moment WiFi connects, and it used to
  // report every sensor as 0 because nothing had been measured yet.
  primeReadings();
  // Says why a connection attempt failed (wrong password, network not found, auth timeout...),
  // instead of just a timeout - the only way to tell those apart without a debugger.
  WiFi.onEvent([](WiFiEvent_t, WiFiEventInfo_t info) {
    wifiAssociated = false;
    wifi_err_reason_t reason = (wifi_err_reason_t)info.wifi_sta_disconnected.reason;
    Serial.printf("WiFi disconnected: reason %d (%s)\n", reason, WiFi.disconnectReasonName(reason));
  }, ARDUINO_EVENT_WIFI_STA_DISCONNECTED);
  WiFi.onEvent([](WiFiEvent_t, WiFiEventInfo_t) {
    wifiAssociatedAt = millis();
    wifiAssociated = true;
    Serial.println("WiFi associated with the access point; waiting for an IP (DHCP)...");
  }, ARDUINO_EVENT_WIFI_STA_CONNECTED);
  connectWiFi();
}

// Triggered by sending the line "CALIBRATE" over Serial. Pauses normal
// sampling for CALIBRATION_DURATION_MS, records every reading during that
// window (the room should be quiet), and sets loudThreshold from their
// CALIBRATION_PERCENTILE, plus CALIBRATION_MARGIN_DB on top.
// Persisted immediately, so it survives a power-off - no need to recalibrate
// after every reboot.
void runCalibration() {
  Serial.println("CALIBRATING... keep the room quiet for 5 seconds.");

  static int readings[CALIBRATION_MAX_READINGS];
  int readingCount = 0;
  unsigned long start = millis();
  while (millis() - start < CALIBRATION_DURATION_MS && readingCount < CALIBRATION_MAX_READINGS) {
    readings[readingCount++] = readSoundLevel();
  }

  std::sort(readings, readings + readingCount);
  int ambientLevel = readings[(readingCount - 1) * CALIBRATION_PERCENTILE / 100];

  loudThreshold = ambientLevel + CALIBRATION_MARGIN_DB;
  preferences.putInt(PREFS_KEY_LOUD_THRESHOLD, loudThreshold);

  Serial.print("CALIBRATED,");
  Serial.print(loudThreshold);
  Serial.print(",");
  Serial.println(ambientLevel);

  // Reset in case ambient room noise right at calibration's end happened to read as loud.
  isLoud = false;
  loudSampleStreak = 0;
}

// Triggered by sending "SET_LOUD_THRESHOLD <value>" over Serial - sets loudThreshold to an
// explicit value instead of measuring one, for when a calibrated threshold turns out to flag
// the room's normal everyday volume as loud. Persisted the same way as a CALIBRATE result.
void setLoudThreshold(int value) {
  if (value <= 0) {
    Serial.println("SET_LOUD_THRESHOLD needs a positive number of dB, e.g. SET_LOUD_THRESHOLD 75");
    return;
  }

  loudThreshold = value;
  preferences.putInt(PREFS_KEY_LOUD_THRESHOLD, loudThreshold);

  Serial.print("LOUD_THRESHOLD_SET,");
  Serial.println(loudThreshold);

  isLoud = false;
  loudSampleStreak = 0;
}

// The MQ sensors' analog lines pick up occasional single-sample spikes (on the v1.4 board a
// 15-minute clean-air log showed CO jumping 0..610 and smoke 191..995 around steady medians of
// ~141/~442) - electrical noise, not gas. Every gas reading is therefore the median of
// GAS_ADC_SAMPLES back-to-back conversions, which discards those outliers (~10us each, so the
// whole read stays well under a millisecond).
const int GAS_ADC_SAMPLES = 15;

int readGasSensor(int pin) {
  int samples[GAS_ADC_SAMPLES];
  for (int i = 0; i < GAS_ADC_SAMPLES; i++) {
    int value = analogRead(pin);
    int j = i;
    for (; j > 0 && samples[j - 1] > value; j--) {
      samples[j] = samples[j - 1];
    }
    samples[j] = value;
  }
  return samples[GAS_ADC_SAMPLES / 2];
}

// Triggered by sending "CALIBRATE_CO" over Serial - independent from the sound sensor's
// CALIBRATE command, so recalibrating one sensor never disturbs the other's saved threshold.
// Measures this specific MQ-7 unit's clean-air baseline (accounts for manufacturing variance
// between individual sensors) and sets coAlertThreshold to that peak plus a safety margin.
// Persisted immediately, survives a power-off.
void runCoCalibration() {
  Serial.println("CALIBRATING CO... keep the air clean for 30 seconds.");

  int cleanAirPeak = 0;
  unsigned long start = millis();
  while (millis() - start < CO_CALIBRATION_DURATION_MS) {
    int value = readGasSensor(CO_SENSOR_PIN);
    if (value > cleanAirPeak) {
      cleanAirPeak = value;
    }
    delay(10);
  }

  int calibratedThreshold = cleanAirPeak + CO_CALIBRATION_MARGIN;
  if (calibratedThreshold > MAX_CO_ALERT_THRESHOLD) {
    // Not clean air (or a faulty sensor) - keep the current threshold rather than raise it.
    Serial.print("CALIBRATION_REJECTED_CO,");
    Serial.print(calibratedThreshold);
    Serial.print(",");
    Serial.println(MAX_CO_ALERT_THRESHOLD);
    return;
  }

  coAlertThreshold = calibratedThreshold;
  preferences.putInt(PREFS_KEY_CO_THRESHOLD, coAlertThreshold);

  Serial.print("CALIBRATED_CO,");
  Serial.print(coAlertThreshold);
  Serial.print(",");
  Serial.println(cleanAirPeak);

  // Avoid a spurious sustained-high reading firing immediately after calibration if the air
  // was mid-drift from the sensor's own warm-up when the window ended.
  coHighSince = 0;
}

// Triggered by sending "CALIBRATE_SMOKE" over Serial - independent from the other two
// calibration commands, same shape as runCoCalibration(). Measures this specific MQ-2 unit's
// clean-air baseline and sets smokeAlertThreshold to that peak plus a safety margin.
void runSmokeCalibration() {
  Serial.println("CALIBRATING SMOKE... keep the air clean for 30 seconds.");

  int cleanAirPeak = 0;
  unsigned long start = millis();
  while (millis() - start < SMOKE_CALIBRATION_DURATION_MS) {
    int value = readGasSensor(SMOKE_SENSOR_PIN);
    if (value > cleanAirPeak) {
      cleanAirPeak = value;
    }
    delay(10);
  }

  int calibratedThreshold = cleanAirPeak + SMOKE_CALIBRATION_MARGIN;
  if (calibratedThreshold > MAX_SMOKE_ALERT_THRESHOLD) {
    // Same as runCoCalibration: reject rather than raise the threshold.
    Serial.print("CALIBRATION_REJECTED_SMOKE,");
    Serial.print(calibratedThreshold);
    Serial.print(",");
    Serial.println(MAX_SMOKE_ALERT_THRESHOLD);
    return;
  }

  smokeAlertThreshold = calibratedThreshold;
  preferences.putInt(PREFS_KEY_SMOKE_THRESHOLD, smokeAlertThreshold);

  Serial.print("CALIBRATED_SMOKE,");
  Serial.print(smokeAlertThreshold);
  Serial.print(",");
  Serial.println(cleanAirPeak);

  // Avoid a spurious alert immediately after calibration if the air was mid-drift from the
  // sensor's own warm-up when the window ended.
  smokeHighSince = 0;
  wasSmokeAlerting = false;
}

// Defined further down (after updateBuzzer(), which it calls) - forward-declared here so
// checkSerialCommand() can dispatch to it despite appearing earlier in the file.
void testBuzzer();

// Compares every byte regardless of where the first mismatch is, so response timing doesn't
// leak how much of a guessed PIN was right.
bool pinMatches(const String& candidate) {
  size_t expectedLength = strlen(SERIAL_ADMIN_PIN);
  unsigned char diff = candidate.length() == expectedLength ? 0 : 1;
  for (size_t i = 0; i < expectedLength; i++) {
    char c = i < candidate.length() ? candidate[i] : 0;
    diff |= c ^ SERIAL_ADMIN_PIN[i];
  }
  return diff == 0;
}

unsigned long serialLockedUntil = 0; // 0 means "not locked out"

// Threshold-changing commands take SERIAL_ADMIN_PIN (secrets.h) as their last word:
//   CALIBRATE <pin> | CALIBRATE_CO <pin> | CALIBRATE_SMOKE <pin> | SET_LOUD_THRESHOLD <value> <pin>
// TEST_BUZZER stays open - it only makes noise, and staff can already trigger it remotely.
void checkSerialCommand() {
  if (!Serial.available()) {
    return;
  }

  String command = Serial.readStringUntil('\n');
  command.trim();

  if (command == "TEST_BUZZER") {
    testBuzzer();
    return;
  }

  int lastSpace = command.lastIndexOf(' ');
  if (lastSpace < 0) {
    if (command == "CALIBRATE" || command == "CALIBRATE_CO" || command == "CALIBRATE_SMOKE") {
      Serial.println("PIN_REQUIRED");
    }
    return;
  }
  String action = command.substring(0, lastSpace);
  String pin = command.substring(lastSpace + 1);

  bool known = action == "CALIBRATE" || action == "CALIBRATE_CO" || action == "CALIBRATE_SMOKE" ||
               action.startsWith("SET_LOUD_THRESHOLD ");
  if (!known) {
    return;
  }

  if (serialLockedUntil != 0 && (long)(millis() - serialLockedUntil) < 0) {
    Serial.println("PIN_LOCKED");
    return;
  }
  if (!pinMatches(pin)) {
    serialLockedUntil = millis() + SERIAL_PIN_FAILURE_LOCKOUT_MS;
    Serial.println("PIN_REJECTED");
    return;
  }
  serialLockedUntil = 0;

  if (action == "CALIBRATE") {
    runCalibration();
  } else if (action == "CALIBRATE_CO") {
    runCoCalibration();
  } else if (action == "CALIBRATE_SMOKE") {
    runSmokeCalibration();
  } else {
    setLoudThreshold(action.substring(strlen("SET_LOUD_THRESHOLD ")).toInt());
  }
}

// Only called for an actual ALERT (repeated loud noise, sustained elevated CO, or a smoke
// threshold crossing), not every raw sample - keeps server/notification traffic to genuine
// incidents. `threshold` is this sensor's own calibrated alert threshold (loudThreshold,
// coAlertThreshold, or smokeAlertThreshold) at the moment of the alert - reported alongside
// the raw level so the Sensors page can show the reading relative to what actually triggered
// it, instead of a bare uncalibrated number. Always the sensor's normal alert threshold, even
// for an emergency-tier alert, so "threshold" means the same thing everywhere it's shown.
// The alert body; level/threshold are left out when NO_VALUE (connection events have neither).
String alertBody(const char* sensor, int32_t level, int32_t threshold, const String& detail) {
  String body = String("{\"deviceId\":\"") + DEVICE_ID + "\",\"sensor\":\"" + sensor + "\"";
  if (level != NO_VALUE) {
    body += String(",\"level\":") + level;
  }
  if (threshold != NO_VALUE) {
    body += String(",\"threshold\":") + threshold;
  }
  body += ",\"detail\":\"" + detail + "\"}";
  return body;
}

// Returns the HTTP status, or 0 without WiFi (HTTPClient's own errors are negative).
int postAlertStatus(const String& body) {
  if (WiFi.status() != WL_CONNECTED) {
    return 0;
  }

  HTTPClient http;
  String url = String("https://") + API_HOST + API_AMBIENT_ALERTS_PATH;
  http.begin(secureClient, url);
  http.addHeader("Content-Type", "application/json");
  http.addHeader("Authorization", String("Bearer ") + AMBIENT_API_KEY);

  int statusCode = http.POST(body);
  Serial.print("POST ");
  Serial.print(url);
  Serial.print(" -> ");
  Serial.println(statusCode);
  http.end();
  return statusCode;
}

bool isDelivered(int statusCode) {
  return statusCode >= 200 && statusCode < 300;
}

// The server read the request and refused its content - sending it again can't succeed. Not
// 401/403 (a wrong API key is fixable on the server side) or 429 (rate limit).
bool isPermanentlyRejected(int statusCode) {
  return statusCode == 400 || statusCode == 413 || statusCode == 422;
}

bool postAlert(const String& body) {
  return isDelivered(postAlertStatus(body));
}

void saveOfflineQueue() {
  if (offlineCount == 0) {
    offlinePrefs.remove("queue");
  } else {
    offlinePrefs.putBytes("queue", offlineQueue, offlineCount * sizeof(OfflineEntry));
  }
  offlinePrefs.putUInt("dropped", offlineDropped);
  lastOfflineSaveAt = millis();
}

void queueOffline(const char* sensor, int32_t level, int32_t threshold, const String& detail) {
  uint32_t nowSec = millis() / 1000;
  if (offlineCount > 0 && strcmp(sensor, CONNECTION_SENSOR) != 0) {
    OfflineEntry& last = offlineQueue[offlineCount - 1];
    if (strcmp(last.sensor, sensor) == 0 && last.bootCount == bootCount && nowSec - last.lastSec <= OFFLINE_MERGE_SEC) {
      last.repeats++;
      last.lastSec = nowSec;
      if (level != NO_VALUE && level > last.level) {
        last.level = level;  // report the worst reading of the run
      }
      if (millis() - lastOfflineSaveAt >= OFFLINE_MERGE_SAVE_MS) {
        saveOfflineQueue();
      }
      return;
    }
  }

  if (offlineCount == OFFLINE_QUEUE_MAX) {
    // Full: keep the newest, count what was pushed out so the server still hears about it.
    memmove(&offlineQueue[0], &offlineQueue[1], (OFFLINE_QUEUE_MAX - 1) * sizeof(OfflineEntry));
    offlineCount--;
    offlineDropped++;
  }
  OfflineEntry& entry = offlineQueue[offlineCount++];
  memset(&entry, 0, sizeof(entry));
  strlcpy(entry.sensor, sensor, sizeof(entry.sensor));
  entry.level = level;
  entry.threshold = threshold;
  entry.bootCount = bootCount;
  entry.uptimeSec = nowSec;
  entry.lastSec = nowSec;
  strlcpy(entry.detail, detail.c_str(), sizeof(entry.detail));
  saveOfflineQueue();

  Serial.print("OFFLINE_SAVED,");
  Serial.print(sensor);
  Serial.print(",");
  Serial.print(offlineCount);
  Serial.println(" waiting");
}

// "3 h 12 min", "4 min 5 s", "12 s"
String formatDuration(uint32_t seconds) {
  if (seconds >= 3600) {
    return String(seconds / 3600) + " h " + String((seconds % 3600) / 60) + " min";
  }
  if (seconds >= 60) {
    return String(seconds / 60) + " min " + String(seconds % 60) + " s";
  }
  return String(seconds) + " s";
}

// Appended to a delayed entry's detail. The device has no clock, so times are given relative
// to now (same power-on) or to the power-on they happened in.
String delayNote(const OfflineEntry& entry) {
  String note;
  if (entry.bootCount == bootCount) {
    note = " [enviado con retraso: ocurrió hace " + formatDuration(millis() / 1000 - entry.uptimeSec);
    if (entry.repeats > 0) {
      note += ", se repitió " + String(entry.repeats) + " veces más, la última hace " +
              formatDuration(millis() / 1000 - entry.lastSec);
    }
  } else {
    note = " [enviado con retraso: ocurrió antes de un reinicio, a los " + formatDuration(entry.uptimeSec) +
           " de encendido";
    if (entry.repeats > 0) {
      note += ", se repitió " + String(entry.repeats) + " veces más durante " +
              formatDuration(entry.lastSec - entry.uptimeSec);
    }
  }
  return note + "]";
}

// Only called for an actual ALERT (repeated loud noise, sustained elevated CO, or a smoke
// threshold crossing), not every raw sample - keeps server/notification traffic to genuine
// incidents. `threshold` is this sensor's own calibrated alert threshold (loudThreshold,
// coAlertThreshold, or smokeAlertThreshold) at the moment of the alert - reported alongside
// the raw level so the Sensors page can show the reading relative to what actually triggered
// it, instead of a bare uncalibrated number. Always the sensor's normal alert threshold, even
// for an emergency-tier alert, so "threshold" means the same thing everywhere it's shown.
// Sent right away even if older entries are still waiting, so an emergency is never stuck
// behind a backlog; if it can't be delivered it joins the offline log.
void sendAmbientAlert(const String& sensor, int level, int threshold, const String& detail) {
  if (postAlert(alertBody(sensor.c_str(), level, threshold, detail))) {
    return;
  }
  Serial.println("Alert not delivered - saved to the offline log, will send when back online.");
  queueOffline(sensor.c_str(), level, threshold, detail);
}

void sendConnectionEvent(const String& detail) {
  sendAmbientAlert(CONNECTION_SENSOR, NO_VALUE, NO_VALUE, detail);
}

const char* resetReasonText(esp_reset_reason_t reason) {
  switch (reason) {
    case ESP_RST_POWERON:
      return "se encendió (lo desenchufaron, se cortó la luz o se apretó el botón de reinicio)";
    case ESP_RST_BROWNOUT:
      return "se reinició por una caída de tensión en la alimentación";
    case ESP_RST_SW:
      return "se reinició por software";
    case ESP_RST_PANIC:
      return "se reinició por un error del programa";
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT:
      return "se reinició porque el programa se colgó";
    case ESP_RST_EXT:
      return "se reinició desde el pin de reinicio";
    default:
      return "se reinició por un motivo desconocido";
  }
}

// Called once from setup(), before WiFi: loads whatever an earlier power-on couldn't send,
// counts this power-on, and logs the restart itself - so unplugging the device always reaches
// the server, even if it's plugged back in somewhere without WiFi.
void beginOfflineLog() {
  offlinePrefs.begin(OFFLINE_NAMESPACE, false);
  bootCount = offlinePrefs.getUInt("boots", 0) + 1;
  offlinePrefs.putUInt("boots", bootCount);

  size_t stored = offlinePrefs.isKey("queue") ? offlinePrefs.getBytesLength("queue") : 0;
  if (stored % sizeof(OfflineEntry) != 0 || stored > sizeof(offlineQueue)) {
    stored = 0;  // written by a firmware with a different entry layout - can't be read safely
  }
  offlineCount = stored > 0 ? offlinePrefs.getBytes("queue", offlineQueue, stored) / sizeof(OfflineEntry) : 0;
  offlineDropped = offlinePrefs.getUInt("dropped", 0);

  Serial.print("Boot #");
  Serial.print(bootCount);
  Serial.print(", ");
  Serial.print(offlineCount);
  Serial.println(" offline entries waiting.");

  // Not sent directly: nothing is connected yet. The backlog sender delivers it once online.
  queueOffline(CONNECTION_SENSOR, NO_VALUE, NO_VALUE,
               String("El aparato ") + resetReasonText(esp_reset_reason()) + ".");
}

// Called on every WiFi state change. A drop is written to flash at once (a flag that survives a
// power cut); when the connection comes back, the outage is reported with its length, or as
// "lost before a restart" if the device was switched off before it recovered.
void noteWifiChange(bool connected) {
  if (!connected) {
    if (!offlinePrefs.getBool("wifiLost", false)) {
      offlinePrefs.putBool("wifiLost", true);
      offlinePrefs.putUInt("lostBoot", bootCount);
      offlinePrefs.putUInt("lostSec", millis() / 1000);
      Serial.println("WIFI_LOST saved to the offline log.");
    }
    return;
  }

  if (!offlinePrefs.getBool("wifiLost", false)) {
    return;
  }
  uint32_t lostBoot = offlinePrefs.getUInt("lostBoot", 0);
  uint32_t lostSec = offlinePrefs.getUInt("lostSec", 0);
  offlinePrefs.putBool("wifiLost", false);

  if (lostBoot == bootCount) {
    String detail = "El aparato estuvo sin conexión WiFi durante " + formatDuration(millis() / 1000 - lostSec) + ".";
    if (offlineCount > 0) {
      detail += " Los avisos de ese tiempo se envían a continuación.";
    }
    sendConnectionEvent(detail);
  } else {
    sendConnectionEvent("El aparato perdió la conexión WiFi a los " + formatDuration(lostSec) +
                        " de encendido y se apagó o reinició antes de recuperarla.");
  }
}

// Called every loop(): while online, sends the oldest waiting entry, one every
// OFFLINE_SEND_SPACING_MS. Removed from flash only after the server accepts it.
void sendOfflineBacklog(unsigned long now) {
  if (WiFi.status() != WL_CONNECTED || now - lastOfflineSendAt < offlineSendWaitMs) {
    return;
  }

  if (offlineCount == 0) {
    if (offlineDropped == 0) {
      return;
    }
    lastOfflineSendAt = now;
    String detail = "El registro sin conexión se llenó y se descartaron los " + String(offlineDropped) +
                    " avisos más antiguos.";
    if (postAlert(alertBody(CONNECTION_SENSOR, NO_VALUE, NO_VALUE, detail))) {
      offlineDropped = 0;
      saveOfflineQueue();
      offlineSendWaitMs = OFFLINE_SEND_SPACING_MS;
    } else {
      offlineSendWaitMs = OFFLINE_RETRY_MS;
    }
    return;
  }

  lastOfflineSendAt = now;
  const OfflineEntry& entry = offlineQueue[0];
  int statusCode = postAlertStatus(alertBody(entry.sensor, entry.level, entry.threshold, String(entry.detail) + delayNote(entry)));
  if (isPermanentlyRejected(statusCode)) {
    Serial.print("OFFLINE_REJECTED,");
    Serial.print(entry.sensor);
    Serial.print(",");
    Serial.println(entry.detail);
  }
  if (isDelivered(statusCode) || isPermanentlyRejected(statusCode)) {
    memmove(&offlineQueue[0], &offlineQueue[1], (offlineCount - 1) * sizeof(OfflineEntry));
    offlineCount--;
    saveOfflineQueue();
    offlineSendWaitMs = OFFLINE_SEND_SPACING_MS;
  } else {
    offlineSendWaitMs = OFFLINE_RETRY_MS;
  }
}

// Sent once right after WiFi connects, then every HEARTBEAT_INTERVAL_MS - proves the device
// is alive even when nothing is currently alert-worthy, and reports each sensor's latest
// reading so the Sensors page has something to show (for sound, the average level since the
// previous heartbeat - see takeAverageSoundLevel()).
void sendHeartbeat(int currentSoundLevel, int currentCoLevel, int currentSmokeLevel, int currentTemperature, int currentHumidity) {
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("Skipping heartbeat POST: WiFi not connected.");
    return;
  }

  HTTPClient http;
  String url = String("https://") + API_HOST + API_AMBIENT_HEARTBEAT_PATH;
  http.begin(secureClient, url);
  http.addHeader("Content-Type", "application/json");
  http.addHeader("Authorization", String("Bearer ") + AMBIENT_API_KEY);

  // sound/co/smoke each report their own current calibrated alert threshold (loudThreshold,
  // coAlertThreshold, smokeAlertThreshold - all globals, read directly rather than threaded
  // through as parameters) alongside the raw level - see sendAmbientAlert's comment for why.
  // temperature/humidity have no threshold concept, so that key is simply omitted for them;
  // AmbientReadingDto treats it as optional either way.
  String body = String("{\"deviceId\":\"") + DEVICE_ID + "\",\"deviceName\":\"" + DEVICE_NAME +
                "\",\"firmwareVersion\":\"" + FIRMWARE_VERSION +
                "\",\"readings\":[{\"sensor\":\"sound\",\"level\":" + currentSoundLevel +
                ",\"threshold\":" + loudThreshold +
                "},{\"sensor\":\"co\",\"level\":" + currentCoLevel +
                ",\"threshold\":" + coAlertThreshold +
                "},{\"sensor\":\"smoke\",\"level\":" + currentSmokeLevel +
                ",\"threshold\":" + smokeAlertThreshold +
                "},{\"sensor\":\"temperature\",\"level\":" + currentTemperature +
                "},{\"sensor\":\"humidity\",\"level\":" + currentHumidity + "}]}";

  int statusCode = http.POST(body);
  Serial.print("RSSI ");
  Serial.print(WiFi.RSSI());
  Serial.print(" dBm, ");
  Serial.print("HEARTBEAT POST ");
  Serial.print(url);
  Serial.print(" -> ");
  Serial.println(statusCode);

  // The heartbeat response carries any command the admin page queued for this device (see
  // AmbientService.recordHeartbeat on the API side) - "TEST_BUZZER" is the only one that
  // exists today, so a plain substring check is enough; a real JSON parser would only be
  // worth adding once there's more than one possible command.
  if (statusCode == 200) {
    String response = http.getString();
    if (response.indexOf("TEST_BUZZER") >= 0) {
      testBuzzer();
    }
  }

  http.end();
}

void recordLoudEvent(unsigned long now, int analogValue) {
  Serial.print("EVENT,");
  Serial.print(now);
  Serial.print(",");
  Serial.println(analogValue);

  loudEventTimes[loudEventIndex] = now;
  loudEventIndex = (loudEventIndex + 1) % REPEAT_COUNT;
  if (loudEventsRecorded < REPEAT_COUNT) {
    loudEventsRecorded++;
  }

  if (loudEventsRecorded == REPEAT_COUNT) {
    // The slot we're about to overwrite next holds the oldest of the last
    // REPEAT_COUNT events.
    unsigned long oldest = loudEventTimes[loudEventIndex];
    if (now - oldest <= REPEAT_WINDOW_MS) {
      String detail = String(REPEAT_COUNT) + " loud events within " + REPEAT_WINDOW_MS + "ms";

      Serial.print("ALERT,");
      Serial.print(now);
      Serial.print(",");
      Serial.println(detail);

      sendAmbientAlert("sound", analogValue, loudThreshold, detail);
    }
  }
}

// Called with every sound reading. Enters the loud state (and records an event) after
// LOUD_SUSTAIN_SAMPLES consecutive readings at/above loudThreshold, records another event every
// LOUD_REPEAT_MS it stays loud, and leaves it once a reading drops LOUD_RELEASE_DB below the
// threshold.
void updateLoudState(unsigned long now, int analogValue) {
  if (!isLoud) {
    loudSampleStreak = analogValue >= loudThreshold ? loudSampleStreak + 1 : 0;
    if (loudSampleStreak >= LOUD_SUSTAIN_SAMPLES) {
      isLoud = true;
      lastLoudEventAt = now;
      recordLoudEvent(now, analogValue);
    }
    return;
  }

  if (analogValue < loudThreshold - LOUD_RELEASE_DB) {
    isLoud = false;
    loudSampleStreak = 0;
  } else if (now - lastLoudEventAt >= LOUD_REPEAT_MS) {
    lastLoudEventAt = now;
    recordLoudEvent(now, analogValue);
  }
}

// Average sound level since the last call (i.e. since the last heartbeat), then starts a new
// interval. Falls back to the latest reading if none were taken in between.
int takeAverageSoundLevel() {
  int average = soundLevelCount > 0 ? soundLevelSum / soundLevelCount : lastAnalogValue;
  soundLevelSum = 0;
  soundLevelCount = 0;
  return average;
}

// Unlike the sound sensor's ~250ms loud detection, CO danger comes from a sustained elevated
// reading, not a brief crossing - a single noisy ADC sample shouldn't trigger an alert. Tracks
// how long the reading has stayed at/above coAlertThreshold, and only alerts once that's held
// for CO_SUSTAINED_MS. While it remains elevated, re-sends at most every CO_REALERT_INTERVAL_MS
// as a "still elevated" ping - the API dedupes repeated alerts for the same device+sensor into
// one open notification, so this isn't new-notification spam.
void checkCoAlert(unsigned long now, int coValue) {
  bool isHigh = coValue >= coAlertThreshold;

  if (!isHigh) {
    coHighSince = 0;
    return;
  }

  if (coHighSince == 0) {
    coHighSince = now;
    Serial.print("CO_HIGH,");
    Serial.print(now);
    Serial.print(",");
    Serial.println(coValue);
    return;
  }

  unsigned long highDuration = now - coHighSince;
  if (highDuration < CO_SUSTAINED_MS) {
    return;
  }

  if (lastCoAlertAt != 0 && now - lastCoAlertAt < CO_REALERT_INTERVAL_MS) {
    return;
  }

  String detail = "CO level sustained at/above " + String(coAlertThreshold) + " for " + String(highDuration) +
                  "ms (current: " + String(coValue) + ")";

  Serial.print("CO_ALERT,");
  Serial.print(now);
  Serial.print(",");
  Serial.println(detail);

  sendAmbientAlert("co", coValue, coAlertThreshold, detail);
  lastCoAlertAt = now;
}

// Smoke is urgent, unlike CO's sustained-exposure model - alerts once the (median-filtered)
// reading has stayed at/above threshold for SMOKE_SUSTAINED_MS (a few seconds, so a stray noise
// spike can't fire it) instead of waiting a minute. While it stays
// elevated, re-sends at most every SMOKE_REALERT_INTERVAL_MS - avoids spamming the API from
// ADC noise bouncing right at the threshold, while still re-confirming reasonably often.
void checkSmokeAlert(unsigned long now, int smokeValue) {
  bool isHigh = smokeValue >= smokeAlertThreshold;

  if (!isHigh) {
    smokeHighSince = 0;
    wasSmokeAlerting = false;
    return;
  }

  if (smokeHighSince == 0) {
    smokeHighSince = now;
  }
  if (now - smokeHighSince < SMOKE_SUSTAINED_MS) {
    return;
  }

  bool justCrossed = !wasSmokeAlerting;
  wasSmokeAlerting = true;

  if (!justCrossed && lastSmokeAlertAt != 0 && now - lastSmokeAlertAt < SMOKE_REALERT_INTERVAL_MS) {
    return;
  }

  String detail = "Smoke level at/above " + String(smokeAlertThreshold) + " (current: " + String(smokeValue) + ")";

  Serial.print("SMOKE_ALERT,");
  Serial.print(now);
  Serial.print(",");
  Serial.println(detail);

  sendAmbientAlert("smoke", smokeValue, smokeAlertThreshold, detail);
  lastSmokeAlertAt = now;
}

// "Emergency" tier on top of the normal smoke alert above: requires a much higher reading
// (smokeAlertThreshold * EMERGENCY_THRESHOLD_MULTIPLIER) sustained for EMERGENCY_SUSTAINED_MS,
// not just an instantaneous crossing. Drives the physical buzzer (see updateBuzzer()) and fires
// its own API alert once, on the rising edge into the emergency state - the existing immediate
// smoke alert above already keeps staff informed while it stays elevated, so this only needs to
// announce the emergency starting, not repeat it every loop.
void checkSmokeEmergency(unsigned long now, int smokeValue) {
  int emergencyThreshold = min(smokeAlertThreshold * EMERGENCY_THRESHOLD_MULTIPLIER, MAX_EMERGENCY_THRESHOLD);
  bool isEmergencyHigh = smokeValue >= emergencyThreshold;

  if (!isEmergencyHigh) {
    smokeEmergencyHighSince = 0;
    smokeEmergencyActive = false;
    return;
  }

  if (smokeEmergencyHighSince == 0) {
    smokeEmergencyHighSince = now;
  }

  unsigned long highDuration = now - smokeEmergencyHighSince;
  bool wasActive = smokeEmergencyActive;
  smokeEmergencyActive = highDuration >= EMERGENCY_SUSTAINED_MS;

  if (smokeEmergencyActive && !wasActive) {
    String detail = "EMERGENCIA: smoke level sustained at/above " + String(emergencyThreshold) + " for " +
                    String(highDuration) + "ms (current: " + String(smokeValue) + ")";

    Serial.print("SMOKE_EMERGENCY,");
    Serial.print(now);
    Serial.print(",");
    Serial.println(detail);

    sendAmbientAlert("smoke", smokeValue, smokeAlertThreshold, detail);
  }
}

// Same shape as checkSmokeEmergency, for CO - independent from checkCoAlert's own "since" state
// (coHighSince), since the normal alert threshold and the (higher) emergency threshold are
// crossed at different moments.
void checkCoEmergency(unsigned long now, int coValue) {
  int emergencyThreshold = min(coAlertThreshold * EMERGENCY_THRESHOLD_MULTIPLIER, MAX_EMERGENCY_THRESHOLD);
  bool isEmergencyHigh = coValue >= emergencyThreshold;

  if (!isEmergencyHigh) {
    coEmergencyHighSince = 0;
    coEmergencyActive = false;
    return;
  }

  if (coEmergencyHighSince == 0) {
    coEmergencyHighSince = now;
  }

  unsigned long highDuration = now - coEmergencyHighSince;
  bool wasActive = coEmergencyActive;
  coEmergencyActive = highDuration >= EMERGENCY_SUSTAINED_MS;

  if (coEmergencyActive && !wasActive) {
    String detail = "EMERGENCIA: CO level sustained at/above " + String(emergencyThreshold) + " for " +
                    String(highDuration) + "ms (current: " + String(coValue) + ")";

    Serial.print("CO_EMERGENCY,");
    Serial.print(now);
    Serial.print(",");
    Serial.println(detail);

    sendAmbientAlert("co", coValue, coAlertThreshold, detail);
  }
}

// Sounds the physical buzzer for as long as either gas sensor is in its emergency state -
// auto-clears the instant both drop back below their emergency thresholds, no separate
// acknowledgment/reset mechanism needed.
void updateBuzzer() {
  digitalWrite(BUZZER_PIN, (smokeEmergencyActive || coEmergencyActive) ? HIGH : LOW);
}

// Triggered by sending "TEST_BUZZER" over Serial, or remotely from the admin page (delivered
// through the next heartbeat response - see sendHeartbeat). Beeps for exactly one second so
// staff can confirm the buzzer itself works without needing a real smoke/CO emergency. Restores
// the pin via updateBuzzer() afterward, rather than forcing it LOW, so testing during an actual
// emergency doesn't silence the real alarm.
void testBuzzer() {
  Serial.println("TEST_BUZZER: beeping for 1 second.");
  digitalWrite(BUZZER_PIN, HIGH);
  delay(1000);
  updateBuzzer();
}

// Passive reporting only, no alerting - the DHT22 gets its own slower, independent sample
// timer (DHT_SAMPLE_INTERVAL_MS) rather than the 100ms loop the analog sensors use, since the
// sensor's datasheet requires at least 2s between reads. A failed read (occasional timing
// glitch or checksum failure) keeps the last known-good value rather than reporting garbage.
// One reading of every sensor, so the heartbeat sent as soon as WiFi connects (see setup)
// carries real values. The DHT22 can't be read until ~2 s after power-up, so this waits for that.
void primeReadings() {
  int soundLevel = readSoundLevel();
  lastAnalogValue = soundLevel;
  soundLevelSum += soundLevel;
  soundLevelCount++;
  lastCoValue = readGasSensor(CO_SENSOR_PIN);
  lastSmokeValue = readGasSensor(SMOKE_SENSOR_PIN);
  while (millis() - bootAt < DHT_STARTUP_MS) {
    delay(10);
  }
  readDht();
  lastDhtSampleAt = millis();
}

void readDht() {
  float humidity = dht.readHumidity();
  float temperature = dht.readTemperature();

  if (isnan(humidity) || isnan(temperature)) {
    Serial.println("DHT22 read failed - keeping last known values.");
    return;
  }

  lastTemperature = (int)round(temperature);
  lastHumidity = (int)round(humidity);

  Serial.print("TEMPERATURE,");
  Serial.println(lastTemperature);
  Serial.print("HUMIDITY,");
  Serial.println(lastHumidity);
}

void loop() {
  checkSerialCommand();
  maintainWiFi();

  unsigned long now = millis();
  bool wifiConnected = WiFi.status() == WL_CONNECTED;

  if (wifiConnected && !wifiWasConnected) {
    // Just connected - either the very first time, or a reconnect after a drop. Report in
    // right away rather than waiting for the next scheduled heartbeat, so the server (and
    // anyone who got a DEVICE_OFFLINE alert) finds out we're back as soon as possible.
    sendHeartbeat(takeAverageSoundLevel(), lastCoValue, lastSmokeValue, lastTemperature, lastHumidity);
    lastHeartbeatAt = now;
    noteWifiChange(true);
  } else if (!wifiConnected && wifiWasConnected) {
    noteWifiChange(false);
  } else if (wifiConnected && now - lastHeartbeatAt >= HEARTBEAT_INTERVAL_MS) {
    sendHeartbeat(takeAverageSoundLevel(), lastCoValue, lastSmokeValue, lastTemperature, lastHumidity);
    lastHeartbeatAt = now;
  }
  wifiWasConnected = wifiConnected;
  sendOfflineBacklog(now);

  // Independent of the 100ms analog-sensor sampling below - the DHT22 needs a much slower,
  // dedicated cadence (see DHT_SAMPLE_INTERVAL_MS), so this check isn't gated by the early
  // return just below it.
  if (now - lastDhtSampleAt >= DHT_SAMPLE_INTERVAL_MS) {
    lastDhtSampleAt = now;
    readDht();
  }

  if (now - lastSampleAt < SAMPLE_INTERVAL_MS) {
    return;
  }
  lastSampleAt = now;

  int analogValue = readSoundLevel();
  lastAnalogValue = analogValue;
  soundLevelSum += analogValue;
  soundLevelCount++;

  Serial.print(now);
  Serial.print(",");
  Serial.println(analogValue);

  updateLoudState(now, analogValue);

  int coValue = readGasSensor(CO_SENSOR_PIN);
  lastCoValue = coValue;

  Serial.print("CO,");
  Serial.print(now);
  Serial.print(",");
  Serial.println(coValue);

  if (now - bootAt >= CO_WARMUP_MS) {
    checkCoAlert(now, coValue);
    checkCoEmergency(now, coValue);
  }

  int smokeValue = readGasSensor(SMOKE_SENSOR_PIN);
  lastSmokeValue = smokeValue;

  Serial.print("SMOKE,");
  Serial.print(now);
  Serial.print(",");
  Serial.println(smokeValue);

  if (now - bootAt >= SMOKE_WARMUP_MS) {
    checkSmokeAlert(now, smokeValue);
    checkSmokeEmergency(now, smokeValue);
  }

  updateBuzzer();
}
