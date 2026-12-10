# Pinout

ESP32-WROOM-32 DevKit (38-pin), on the main board in `pcb/` (v1.3). Pin choices avoid the
boot-strapping pins (0/2/12/15) and the flash SPI pins (6-11) — see each sensor's own comment
in `src/main.cpp` for the reasoning specific to that pin.

Every module plugs into its own JST-XH socket. Pins run 5V · 3V3 · GND · SIG; 5V modules use
a 4-pin socket (their 3V3 pin is left empty), 3V3 modules a 3-pin socket (no 5V pin), so a 5V
module can't be plugged into a 3V3 socket. The mic's socket is 5-pin: 3V3 · GND · WS · SCK · SD.

| Socket | Module              | Supply | Module pins → socket            | ESP32 pin | On the board between SIG and the ESP32 |
|--------|---------------------|--------|---------------------------------|-----------|----------------------------------------|
| MQ7    | MQ-7 (CO)           | 5V     | VCC → 5V, GND → GND, AO → SIG   | GPIO39 (VN) | 10k/20k divider + 1uF to GND (ADC1, input-only) |
| MQ2    | MQ-2 (smoke)        | 5V     | VCC → 5V, GND → GND, AO → SIG   | GPIO34    | 10k/20k divider + 1uF to GND (ADC1, input-only) |
| MIC    | INMP441 (I2S mic)   | 3V3    | VDD → 3V3, GND → GND, WS → WS, SCK → SCK, SD → SD | WS GPIO33, SCK GPIO32, SD GPIO35 | direct (digital I2S) |
| IO25   | spare               | 3V3    | —                               | GPIO25    | direct (digital; ADC2 is unusable with WiFi) |
| BUZ    | Alert buzzer (active) | 5V   | VCC/+ → 5V, GND/- → GND, I/O → SIG | GPIO26 | 1k series resistor                     |
| DHT    | DHT22 (temp/humidity) | 3V3  | VCC → 3V3, GND → GND, DATA → SIG | GPIO27   | direct (digital, single-wire)          |

Module pins not listed: MQ-7/MQ-2 `DO` unconnected; INMP441 `L/R` tied to `GND` on the mic
module itself (it then sends the left channel, which the firmware reads).

## Power

- **USB-C on the DevKit** powers everything, as before. The DevKit's `5V` pin feeds the 5V
  sockets; its `3V3` regulator only feeds the ESP32 and the 3V3 sockets now, since the gas
  sensor heaters moved to 5V.
- **From board v1.5 the 3V3 sockets (MIC, IO25, DHT) get filtered 3V3:** R6 (47 Ω) + C3
  (470 µF), an RC low-pass that keeps a charger's 50/100 Hz ripple out of the mic. Budget a few
  mA in total on those sockets (R6 drops ~0.15 V at 3 mA).
- **Optional screw terminal (J8, "5V IN")**: regulated 5V in → PTC fuse → Schottky diode →
  the same 5V line. Lets the device run with the USB port closed inside the enclosure. Check
  whether your DevKit has a diode on USB VBUS before connecting both at once (otherwise J8
  can back-feed whatever the USB cable is plugged into).
- Budget around 1A: two MQ heaters (~150mA each at 5V) plus WiFi peaks.

## Notes

- **The gas sensor readings changed scale with v1.3.** The heaters now run at their rated 5V
  (more sensitive), and AO reaches the ADC at 2/3 scale through the divider. Re-run
  `CALIBRATE_CO` and `CALIBRATE_SMOKE` in clean air after moving to this board, and check
  `MAX_CO_ALERT_THRESHOLD` / `MAX_SMOKE_ALERT_THRESHOLD` in `include/config.h` against the
  new clean-air readings.
- **MQ-7 and MQ-2's `DO` pins are unused.** Both are on-board threshold comparators with a
  trimmer pot; only the raw analog (`AO`) signal is read, same as the mic amp's `OUT`.
- **DHT22 is digital, not analog** — it doesn't need an ADC-capable pin like the other three.
  Its 3-pin breakout includes the required DATA pull-up resistor on-board. Keep it physically
  away from the MQ sensors and the ESP32: the heaters run hot and would skew its readings.
- **The INMP441 is a digital I2S mic with a fixed sensitivity and no gain control**, so the
  firmware reports sound as an approximate dB SPL (`readSoundLevel()` in `src/main.cpp`). It
  replaced the MAX9814, whose automatic gain control squashed the difference between quiet and
  loud. Keep its cable short (~30 cm at most): it carries a ~1 MHz clock. After switching mics,
  recalibrate (`scripts/calibrate.py`) - the threshold is in dB now.
- **The buzzer is an active buzzer module (has its own oscillator)** — driven with a plain
  digital HIGH/LOW, no `tone()`/PWM needed. At 5V it must be a module that sounds on HIGH
  (NPN driver), which is what the firmware assumes. It only sounds during a declared
  "emergency" (sustained, much-higher-than-alert smoke or CO reading) — see `README.md`.
- **Spare socket (IO25)** isn't used by the firmware yet.

See `README.md` for the full wiring rationale per sensor, the serial protocol, and calibration
instructions.
