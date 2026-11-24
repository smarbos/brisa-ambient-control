// Standalone bring-up sketch for the INMP441 I2S mic wiring - no WiFi, no other sensors, no
// alert/threshold logic, just the sound reading itself. Build and flash with:
//
//   pio run -e sound-sensor-test --target upload --upload-port /dev/ttyUSB0
//
// Then open the Serial Monitor at 115200 baud. Flash the real firmware back with the default
// `esp32dev` environment when done (see the main README).
#include <Arduino.h>
#include <driver/i2s.h>
#include <math.h>

// See ../../PINOUT.md - same pins and I2S setup as the real firmware's setupMic() (src/main.cpp).
const int MIC_SD_PIN = 35;
const int MIC_SCK_PIN = 32;
const int MIC_WS_PIN = 33;
const int SAMPLE_RATE = 16000;
const int WINDOW_SAMPLES = SAMPLE_RATE / 20; // 50ms, same window as readSoundLevel()

int32_t samples[WINDOW_SAMPLES];

void setup() {
  Serial.begin(115200);
  delay(500);

  i2s_config_t config = {};
  config.mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX);
  config.sample_rate = SAMPLE_RATE;
  config.bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT;
  config.channel_format = I2S_CHANNEL_FMT_ONLY_LEFT;
  config.communication_format = I2S_COMM_FORMAT_STAND_I2S;
  config.intr_alloc_flags = ESP_INTR_FLAG_LEVEL1;
  config.dma_buf_count = 4;
  config.dma_buf_len = 256;

  i2s_pin_config_t pins = {};
  pins.mck_io_num = I2S_PIN_NO_CHANGE;
  pins.bck_io_num = MIC_SCK_PIN;
  pins.ws_io_num = MIC_WS_PIN;
  pins.data_out_num = I2S_PIN_NO_CHANGE;
  pins.data_in_num = MIC_SD_PIN;

  esp_err_t installed = i2s_driver_install(I2S_NUM_0, &config, 0, NULL);
  esp_err_t pinned = i2s_set_pin(I2S_NUM_0, &pins);

  Serial.println("INMP441 bring-up test - SD=GPIO35, SCK=GPIO32, WS=GPIO33, nothing else.");
  Serial.printf("i2s_driver_install: %s, i2s_set_pin: %s\n", esp_err_to_name(installed),
                esp_err_to_name(pinned));
  Serial.println("raw,peakToPeak,db");
  Serial.println("raw: one 24-bit sample. Stuck at 0 or -1 = no data: check SD/SCK/WS wiring and that L/R is tied to GND.");
  Serial.println("peakToPeak: max-min over a 50ms window, for comparison only.");
  Serial.println("db: approximate dB SPL over the same window - the value the real firmware uses.");
  Serial.println("    Expect roughly 30-45 in a quiet room, 60-70 for normal talking, 80+ for loud music.");
}

void loop() {
  size_t bytesRead = 0;
  i2s_read(I2S_NUM_0, samples, sizeof(samples), &bytesRead, portMAX_DELAY);
  int count = bytesRead / sizeof(int32_t);
  if (count == 0) {
    Serial.println("no samples");
    return;
  }

  int32_t minValue = INT32_MAX;
  int32_t maxValue = INT32_MIN;
  double sum = 0;
  double sumOfSquares = 0;
  for (int i = 0; i < count; i++) {
    int32_t sample = samples[i] >> 8;
    if (sample < minValue) minValue = sample;
    if (sample > maxValue) maxValue = sample;
    sum += sample;
    sumOfSquares += (double)sample * sample;
  }
  double mean = sum / count;
  double variance = sumOfSquares / count - mean * mean;
  double rms = variance > 1.0 ? sqrt(variance) : 1.0;
  int db = (int)lround(20.0 * log10(rms / 8388608.0) + 120.0);

  Serial.print(samples[count - 1] >> 8);
  Serial.print(",");
  Serial.print(maxValue - minValue);
  Serial.print(",");
  Serial.println(db);
}
