# ambient-control

ESP32 firmware reading ambient sensors (sound, temperature, smoke) and
reporting them to a server for storage and threshold notifications.

## Hardware

- ESP32-WROOM-32 DevKit, 38-pin, USB-C
- INMP441 I2S MEMS microphone module (6-pin: VDD, GND, SD, SCK, WS, L/R)
- MQ-7 carbon monoxide sensor module (4-pin: VCC, GND, AO, DO)
- MQ-2 smoke/combustible gas sensor module (4-pin: VCC, GND, AO, DO)
- DHT22 temperature/humidity sensor module (3-pin: VCC, DATA, GND)
- Active buzzer module (2-3 pin, has its own oscillator) - alert buzzer

Wiring below is for the main board in `pcb/` (v1.3): each module plugs into
its own JST-XH socket. See `PINOUT.md` for the full pin map.

## Wiring (microphone, INMP441)

| Mic pin | ESP32 pin |
|---------|-----------|
| VDD     | 3V3       |
| GND     | GND       |
| SD      | GPIO35    |
| SCK     | GPIO32    |
| WS      | GPIO33    |
| L/R     | GND (tie it on the mic module) |

A digital I2S mic, read in `setupMic()` / `readSoundLevel()` (`src/main.cpp`). SD is data into
the ESP32, so input-only GPIO35 is fine; SCK and WS are clocks the ESP32 drives, so they need
output-capable pins. L/R to GND makes the mic send the left channel, which is what the firmware
reads. Keep the cable short (~30 cm at most) - it carries a ~1 MHz clock.

It replaced a MAX9814 analog mic amp, whose automatic gain control turned its own gain down as
the room got louder - squashing exactly the quiet/loud difference this device exists to measure.
The INMP441 has no gain control and a fixed, datasheet-specified sensitivity (-26 dBFS for a
94 dB SPL tone), so `readSoundLevel()` turns the RMS of the A-weighted samples into an
approximate sound level in dBA (about +/-1 dB unit to unit - a room-loudness reading, not a
certified sound meter). Being digital, it also doesn't pick up the ADC noise WiFi causes.

**Why A-weighted:** powered from a phone charger or a laptop's USB, 50/100 Hz mains ripple
reaches the mic through its supply. Measured unweighted, that hum alone read ~85 dB in a quiet
room (95% of the energy sat on 50 Hz and its harmonics; on a power bank it was gone).
A-weighting, the standard for noise, cuts 50 Hz by 30 dB and 100 Hz by 19 dB. The filter runs on
the continuous stream (two biquads, `aWeight()`), and each reading covers all the audio since the
previous one.

Bring-up: `pio run -e sound-sensor-test --target upload` flashes a mic-only sketch
(`src/sound_sensor_test/`) that prints the raw sample and dB level, to check the wiring before
the real firmware.

## Wiring (MQ-7 carbon monoxide sensor)

| Sensor pin | ESP32 pin |
|------------|-----------|
| VCC        | 5V        |
| GND        | GND       |
| AO         | GPIO39 (VN), through a 10k/20k divider (+1uF filter) |
| DO         | not connected |

Only the raw analog signal is used - DO is a
threshold comparator with an on-board trimmer, and isn't read. GPIO39 is
another ADC1, input-only pin.

The breakout's heater is wired straight to VCC, so it runs continuously at
5V with no firmware control. AO swings up to ~5V at that supply, which is why
it reaches the ESP32 through the main board's 10k/20k divider (2/3 scale,
never above 3.3V); the 1uF on the divider node smooths ADC noise. A datasheet-correct reading duty-cycles the
heater (~60s at 5V, ~90s at 1.4V) for calibrated ppm values - this board
doesn't expose that, so readings here are a relative CO trend, not a
calibrated ppm measurement.

## Wiring (MQ-2 smoke sensor)

| Sensor pin | ESP32 pin |
|------------|-----------|
| VCC        | 5V        |
| GND        | GND       |
| AO         | GPIO34, through a 10k/20k divider (+1uF filter) |
| DO         | not connected |

Same shape as the MQ-7 breakout: DO unconnected, heater runs continuously at
5V with no firmware control (AO divided down the same way), so readings are a
relative smoke trend.
GPIO34 is another ADC1, input-only pin, distinct from GPIO39 (CO).

## Wiring (DHT22 temperature/humidity sensor)

| Sensor pin | ESP32 pin |
|------------|-----------|
| VCC        | 3V3       |
| DATA       | GPIO27    |
| GND        | GND       |

Unlike the other three sensors, this one is digital (a single-wire
protocol), not analog - GPIO27 is a general-purpose digital pin, not one
of the ADC1 pins the analog sensors use. 3-pin breakouts include the
required pull-up resistor on DATA on-board, so no external component is
needed. Requires the "DHT sensor library" + "Adafruit Unified Sensor"
dependencies (declared in `platformio.ini`'s `lib_deps` - PlatformIO
fetches them automatically on build).

## Wiring (alert buzzer)

| Buzzer pin | ESP32 pin |
|------------|-----------|
| VCC/+      | 5V        |
| GND/-      | GND       |
| I/O        | GPIO26, through a 1k series resistor |

This is an active buzzer (has its own oscillator), so it's driven with a
plain digital HIGH/LOW - no `tone()`/PWM needed. It runs from 5V for full
volume; that only works with a module that sounds on HIGH (an NPN driver,
as this firmware assumes), and the 1k resistor keeps a 5V signal out of the
GPIO if a cable ever ends up in the wrong socket. GPIO26 is a
general-purpose digital output pin, distinct from every other pin already
in use. It only sounds during a declared "emergency" - see the Current
status section below for what that means and how it clears.

## Setup

The device talks to the **production** API at `api.labrisa.com.ar` over
HTTPS (see `include/config.h`), not a local dev stack - so this branch's API
changes (the `ambient` module, its Prisma migrations) need to be deployed
to production, and `AMBIENT_API_KEY` added to production's `.env`, before
a flashed device can authenticate.

1. Copy `include/secrets.h.example` to `include/secrets.h` (gitignored) and
   list every WiFi network the device may join in `WIFI_NETWORKS` (e.g. the
   apartment's and the lab's), in priority order. `AMBIENT_API_KEY` must match the
   `AMBIENT_API_KEY` set in **production's** `.env`, not the local dev one.
2. Before flashing a second physical device (e.g. one per room), change
   `config.h`'s `DEVICE_ID` and `DEVICE_NAME` first - each device needs a
   distinct id or they'll overwrite each other's state on the server (see
   the Sensors page and the "device offline" section below).

TLS is validated against Let's Encrypt's ISRG Root X1, embedded in
`include/root_ca.h` (downloaded and fingerprint-verified, not typed from
memory - see that file's header comment if it ever needs re-downloading).

## Current status

Reading the sound sensor and detecting repeated loud noises locally; on an
`ALERT` (not on every raw sample or single loud `EVENT`), POSTs to the
brisaManager API's `/ambient-alerts`, which logs it and raises a staff
notification (Notifications page + Activity Log's "Alertas ambientales" tab).
The MQ-7 CO and MQ-2 smoke sensors are read the same way, alongside it,
each with its own alert rule (see below). The DHT22 temperature/humidity
sensor is reported passively (heartbeat only, no alerting) on its own
slower timer. On top of its own immediate alert, each gas sensor also has
an "emergency" tier - a sustained, much-higher-than-alert reading - that
sounds the physical alert buzzer (GPIO26) for as long as the emergency
persists, auto-clearing once the reading drops back down. The buzzer can
also be tested on demand - either by sending `TEST_BUZZER` over Serial, or
remotely, by clicking "Probar sirena" for the device on the admin web's
Sensores page (queued on the server, delivered on the device's next
heartbeat - see the API's `AmbientService.recordHeartbeat` - so it can take
up to `HEARTBEAT_INTERVAL_MS`, 30 seconds, to actually beep).

`readSoundLevel()` turns the INMP441 audio since its previous call (~100ms) into an approximate dBA level (see the
microphone wiring section above), which the sound-alerting logic below then compares against
`loudThreshold`.

Serial output (115200 baud):

```
millis,sound_dba                     <- sound level (dBA), every 100ms
EVENT,millis,sound_dba               <- a loud event: sustained loud sound, or another 5s of it
ALERT,millis,5 loud events within 30000ms   <- repeat-noise rule triggered, POSTed to the API
CO,millis,analog                     <- CO sample, every 100ms
CO_HIGH,millis,analog                <- CO reading just crossed coAlertThreshold
CO_ALERT,millis,CO level sustained...  <- stayed elevated for CO_SUSTAINED_MS, POSTed to the API
CO_EMERGENCY,millis,EMERGENCIA: CO level sustained...  <- crossed the (higher) emergency threshold for a full minute; buzzer sounds, POSTed to the API
SMOKE,millis,analog                  <- smoke sample, every 100ms
SMOKE_ALERT,millis,Smoke level at/above...  <- crossed smokeAlertThreshold, POSTed to the API
SMOKE_EMERGENCY,millis,EMERGENCIA: smoke level sustained...  <- crossed the (higher) emergency threshold for a full minute; buzzer sounds, POSTed to the API
TEMPERATURE,celsius                  <- DHT22 sample, every 5s (only on a successful read)
HUMIDITY,percent                     <- DHT22 sample, every 5s (only on a successful read)
TEST_BUZZER: beeping for 1 second.   <- buzzer test triggered (Serial command or admin page)
```

- `loudThreshold` (dBA) marks a sample as "loud" - starts at `DEFAULT_LOUD_THRESHOLD`
  (70 dB, loud conversation or a TV turned up) on a fresh device, but should be
  calibrated for wherever it's actually installed: make sure the room is
  quiet and run `scripts/calibrate.py` (or send the line `CALIBRATE <pin>` from
  the Serial Monitor - see "Serial PIN" below). The firmware samples for 5 seconds, takes the 99th
  percentile of those quiet readings (so one stray spike can't inflate it),
  sets the threshold to that + 10 dB, prints
  `CALIBRATED,threshold,ambientLevel`, and saves it to flash (ESP32 NVS) so
  it survives a power-off - no need to recalibrate after every reboot, only
  when the install location or its background noise changes. The saved key
  changes whenever the reading's units do (`loudDbA` since readings became A-weighted),
  so a threshold calibrated for an older measurement is ignored: recalibrate after updating.
- If the calibrated threshold flags the room's normal everyday volume as
  loud, set it explicitly instead: `scripts/calibrate.py --threshold 75` (or
  send `SET_LOUD_THRESHOLD 75 <pin>`). Prints `LOUD_THRESHOLD_SET,value` and saves
  it to flash the same way. Typical levels: a quiet room ~30-45 dB, normal
  conversation ~60, a TV turned up ~70, a party with music 80-100.
- A sound counts as loud only after 3 consecutive readings (~250ms) at/above
  the threshold - single spikes and one-off claps or bangs don't count - and
  stays loud until a reading drops 3 dB below the threshold, so a level
  hovering right at the threshold isn't counted as many events. An `EVENT` is
  logged when it becomes loud, and again every 5s it stays loud, so
  continuous noise (music, a party) still reaches the repeat rule below.
- The heartbeat reports the average sound level since the previous
  heartbeat, not a single reading.
- An `ALERT` fires when `REPEAT_COUNT` (5) loud events occur within
  `REPEAT_WINDOW_MS` (30000ms), and can re-fire if the pattern continues -
  the server itself dedupes repeat alerts into a single open notification
  (see `api/src/ambient/ambient.service.ts`).
- `coAlertThreshold` marks a reading as elevated - starts at
  `DEFAULT_CO_ALERT_THRESHOLD` (2500, an uncalibrated placeholder) on a fresh
  device. Calibrate it independently from the sound sensor: with the sensor
  in clean air, send `CALIBRATE_CO <pin>`. Same shape as `CALIBRATE` - 5 seconds
  of sampling, sets the threshold to the highest clean-air reading plus a
  margin, prints `CALIBRATED_CO,threshold,cleanAirPeak`, saves to flash.
  Calibration can only make the sensor more sensitive: if the result would
  exceed `MAX_CO_ALERT_THRESHOLD` (2500, `config.h`) it prints
  `CALIBRATION_REJECTED_CO,computed,max` and keeps the old threshold - a
  "clean air" reading that high means the air isn't clean or the sensor is
  faulty. A stored value above the cap is also ignored at boot.
- Unlike the sound sensor's spike detection, a CO reading must stay at/above
  `coAlertThreshold` continuously for `CO_SUSTAINED_MS` (1 minute) before it
  counts as a real exposure - a single noisy sample won't alert. Once
  sustained, it alerts, then re-alerts at most every `CO_REALERT_INTERVAL_MS`
  (5 minutes) while it stays elevated (the server dedupes these into one open
  notification, same as the sound sensor's repeat alerts).
- For `CO_WARMUP_MS` (3 minutes) after boot, CO readings are sampled and
  reported as usual, but alert logic is suppressed - the sensor's reading
  isn't meaningful until it's warmed up, so this avoids a false alert from
  an unstable just-powered-on value.
- `smokeAlertThreshold` marks a reading as elevated smoke - starts at
  `DEFAULT_SMOKE_ALERT_THRESHOLD` (2500, uncalibrated placeholder). Calibrate
  independently with `CALIBRATE_SMOKE <pin>` (clean air, 5 seconds, same shape
  as the other two commands) - prints `CALIBRATED_SMOKE,threshold,cleanAirPeak`,
  capped at `MAX_SMOKE_ALERT_THRESHOLD` (3200 - the MQ-2's clean-air baseline sits
  around 2550-2630, above CO's cap) the same way as CO
  (`CALIBRATION_REJECTED_SMOKE,computed,max`).
- Unlike CO, smoke alerts fire immediately on a threshold crossing (same
  rising-edge shape as the sound sensor's `EVENT`) since smoke response
  needs to be fast, not averaged over time. While it stays elevated, it
  re-alerts at most every `SMOKE_REALERT_INTERVAL_MS` (2 minutes). Also has
  its own `SMOKE_WARMUP_MS` (3 minutes) suppressing alerts right after boot.
- The DHT22 is sampled every `DHT_SAMPLE_INTERVAL_MS` (5 seconds, well above
  its ~2s datasheet minimum) - independent from the 100ms analog-sensor
  loop. No calibration, no threshold, no alerting - just reported, rounded
  to the nearest whole degree/percent. A failed read (occasional timing
  glitch or checksum failure) keeps the last known-good value rather than
  reporting garbage or a stale error as if it were real.
- WiFi connects at boot by trying each network in `WIFI_NETWORKS` in order,
  each with a 15s timeout; sensor sampling and local `ALERT` detection work
  regardless of WiFi state. If it never connected (or drops later),
  `maintainWiFi()` (called every `loop()`) retries every
  `WIFI_RETRY_INTERVAL_MS` (10s), moving on to the next network each time,
  until it's back - covers a router reboot, a temporary outage, or carrying
  the device between the lab and the apartment, without a manual reset.
  The flash isn't encrypted, so every password listed is readable by anyone
  with USB access to the device.
- An "emergency" is a sustained, much-higher-than-alert reading from
  either gas sensor: at/above `smokeAlertThreshold` (or `coAlertThreshold`)
  times `EMERGENCY_THRESHOLD_MULTIPLIER` (2x, but never above
  `MAX_EMERGENCY_THRESHOLD`, 4000 - the 12-bit ADC tops out at 4095, so an
  uncapped 2x of the 2500 default could never be reached), continuously, for
  `EMERGENCY_SUSTAINED_MS` (1 minute) - independent of, and in addition to,
  that sensor's own immediate/sustained alert above. The emergency
  threshold is derived from the sensor's own calibrated alert threshold, so
  it stays proportional across recalibration; there's no separate
  `CALIBRATE_*_EMERGENCY` command. The physical buzzer (GPIO26) sounds for
  as long as either sensor is in its emergency state, and auto-clears the
  instant both drop back below their emergency thresholds - no
  acknowledgment/reset needed. Each emergency also fires its own
  `sendAmbientAlert` once, on the rising edge into the emergency state
  (not repeated every loop, since the buzzer itself is the continuous
  local signal and the existing alert above already re-confirms
  periodically over the API).
- **Serial PIN:** every threshold-changing command (`CALIBRATE`,
  `CALIBRATE_CO`, `CALIBRATE_SMOKE`, `SET_LOUD_THRESHOLD`) takes
  `SERIAL_ADMIN_PIN` from `secrets.h` as its last word. A missing or wrong PIN
  prints `PIN_REQUIRED`/`PIN_REJECTED`, and after a wrong one every command is
  ignored (`PIN_LOCKED`) for 5 seconds. `scripts/calibrate.py` reads the PIN
  from `secrets.h` itself. The API also raises an ambient alert whenever a
  heartbeat reports a CO or smoke threshold different from the last one, so
  a recalibration (legitimate or not) never goes unnoticed.
- `TEST_BUZZER` beeps the buzzer for exactly one second, independent of any
  real emergency - send it over Serial, or trigger it remotely from the
  admin web's Sensores page ("Probar sirena" button). The remote trigger
  works by queuing the command server-side (`AmbientDevice.pendingCommand`)
  and piggybacking it onto the device's next heartbeat response - there's
  no separate inbound channel to the device - so it can take up to
  `HEARTBEAT_INTERVAL_MS` (30 seconds) to actually beep, and delivery is
  best-effort (if the response never reaches the device, the command is
  silently lost; just click the button again).
- Every heartbeat and alert also reports the sensor's own current calibrated
  threshold (`loudThreshold`/`coAlertThreshold`/`smokeAlertThreshold`)
  alongside its raw reading - temperature/humidity have none, so that field
  is simply omitted for them. Sound is an approximate dB SPL; CO and smoke
  are uncalibrated ADC counts (0-4095) with no real-world unit (see "Note on
  MQ-7/MQ-2 accuracy" above), so the Sensors page shows each reading against this threshold
  instead - e.g. "1242 / 2500 (50%)" - rather than a bare number with
  nothing to compare it to.

### Offline log (alerts, WiFi outages and restarts survive power cuts)

Whatever the server should hear about but can't at that moment is written to a small queue in
NVS (namespace `offline`), so it survives reboots and power-offs, and is sent once the device is
online again - one entry every 4 seconds, under the API's 20 requests/minute limit, and removed
from flash only after the server accepts it:

- **An alert that couldn't be delivered** (no WiFi, TLS/connection error, 429, 5xx). It's still
  tried right away first, so an emergency is never stuck behind a backlog.
- **A WiFi outage.** A drop sets a flag in flash immediately. On reconnect the device reports how
  long it was offline; if it was switched off before recovering, it reports that instead.
- **Every restart**, with its cause from `esp_reset_reason()` - power-on (unplugged, power cut or
  the EN button), brownout, crash, watchdog. Queued at boot, so unplugging the device always
  reaches the server, even if it's plugged back in somewhere without WiFi.

They arrive at `/ambient-alerts` like any alert: delayed ones keep their own sensor and get a
note appended to `detail` ("enviado con retraso: ocurrió hace 12 min"); outages and restarts use
the sensor name `conexion`, which the API's generic message builder shows as-is and, not being
`sound`, always notifies staff. The device has no clock, so times are relative to when it's sent
or to the power-on they happened in. No API change was needed: `sensor` is a free string.

Limits: the queue holds 16 entries; when full the oldest are dropped and the count is reported
once it drains. Offline repeats of the same alert within 5 minutes (continuous noise re-raises the
sound alert every 5 s) are merged into one entry with a count, written to flash at most once a
minute - so a power cut can lose up to a minute of that repeat count, never the entry itself.
The server still files delayed sound alerts against the quiet-hours windows at the time they
arrive, not when they happened.

### Heartbeat / device offline detection

Once WiFi connects (initially, or after a reconnect - see above), the
device POSTs a heartbeat to `/ambient-heartbeat` right away, then every
`HEARTBEAT_INTERVAL_MS` (30 seconds) after that - carrying its `deviceId`,
`deviceName`, and each sensor's current reading (sound, CO, smoke,
temperature, and humidity). This
is separate from `/ambient-alerts`: it happens whether or not anything is
alert-worthy, which is what lets the server notice a device that's gone
silent - see `AmbientOfflineSchedulerService` on the API side, which runs
every minute and checks every device's last heartbeat against two
thresholds:

- **3 minutes** (several missed beats in a row): raises a `DEVICE_OFFLINE`
  notification - "may be down".
- **30 minutes**: raises a second, more urgent `DEVICE_OFFLINE`
  notification on top of the first - "still down, go check it, likely
  unplugged/tampered/WiFi outright failed".

Both auto-resolve independently the moment the device's next heartbeat
arrives. The Sensores page itself shows a device as offline once its last
heartbeat is more than 90 seconds old. Each device's last-seen time and latest readings are visible on
the admin UI's "Sensores" page.

All five sensors this device is expected to carry (sound, CO, smoke,
temperature, humidity) are now implemented, along with the alert buzzer.

Note on MQ-7/MQ-2 accuracy: neither breakout exposes heater control, so
readings are a relative trend rather than a datasheet-calibrated ppm
value. If a future revision swaps in a bare sensor with separate heater
pins and a driver transistor, the firmware would need to duty-cycle the
heater (~60s at 5V, ~90s at 1.4V for the MQ-7; MQ-2 typically runs its
heater continuously even in datasheet-correct usage) and only sample
during the appropriate phase for accurate readings - not implemented here.

## Hardening (not done yet - needs the physical device)

The PIN and threshold caps stop casual retuning over USB, but the flash is
still plaintext: anyone with the USB port can dump it with `esptool.py
read_flash` and read the WiFi passwords, `AMBIENT_API_KEY` and
`SERIAL_ADMIN_PIN`, or reflash firmware without the caps. Closing that needs
ESP32 **flash encryption** plus **secure boot v2** (and NVS encryption for
`Preferences`). Both burn eFuses, which is **irreversible**: a mistake can
leave the board unable to accept new firmware. It also needs the ESP-IDF
bootloader configuration (`framework = arduino, espidf` with
`CONFIG_SECURE_FLASH_ENC_ENABLED`, `CONFIG_SECURE_BOOT_V2_ENABLED` and
`CONFIG_NVS_ENCRYPTION` in `sdkconfig.defaults`), and should be tried on a
spare board first. Until then, also:

- put the board in a closed enclosure with the USB port not reachable
  without tools;
- keep a certified, standalone CO detector in the unit regardless - this
  device is a monitoring aid, not a life-safety device.
