# Main board v1.5 (single-sided, through-hole)

96 × 60 mm board made on painted copper-clad pertinax: a diode laser burns the paint off,
then the exposed copper is etched away. Wiring matches `../PINOUT.md`.

| File | Use |
|------|-----|
| `laser-copper-bottom-v1.5.svg` | Laser file. Black = burn. Already mirrored (it's the copper side). |
| `laser-copper-bottom-v1.5-1200dpi.png` | Same as a 1200 DPI bitmap, for image-mode engraving (96 × 60 mm). |
| `assembly-top-v1.5.svg` | Component-side guide. Print at 100% and check the 50 mm bar. |
| `generate_pcb.py` | Regenerates all three. Edit the constants at the top, then run it. |

v1 (70 × 60 mm, 3V3-only, Dupont headers) is in git history before this file's v1.3 commit.

## Changes from v1.4

- **Filtered 3V3 for the sockets (R6 + C3).** The 3V3 run from the ESP32 to the connector stack
  now goes through R6 (47 Ω), and C3 at the bottom of the stack grew from 100 µF to 470 µF:
  together an RC low-pass at ~7 Hz (50 Hz -17 dB, 100 Hz -23 dB). Powered from a phone charger or
  a laptop's USB, 50/100 Hz mains ripple reached the INMP441 through its supply and read as
  ~85 dB of hum in a quiet room (on a power bank it was gone). The MQ7/MQ2/BUZ sockets' 3V3 pins
  are unused, so the mic, the DHT22 and the spare IO25 socket share the filtered line. They draw
  ~3 mA, so R6 drops ~0.15 V (3.15 V left); keep whatever goes on IO25 to a few mA too.
- Everything else (size, holes, pin positions) is unchanged from v1.4.

## Changes from v1.3

- 4 mm narrower (was 100 × 60 mm), to leave a margin on a 100 × 70 mm blank. Same parts,
  same wiring and same 2.54 mm / 2.50 mm pin pitches: the ESP32, its fan-in, the supply risers
  and the bottom-row 5V input all moved 4 mm left. The right-hand mounting holes moved with
  the edge, so the left-to-right hole spacing is now 89 mm (was 93 mm).
- Never scale these files to fit: scaling breaks the pin pitch. Change `W` and the layout
  constants in `generate_pcb.py` instead.

## Changes from v1

- MQ-7, MQ-2 and the buzzer run from 5V: rated heater voltage, a louder buzzer, and the
  heater current no longer goes through the DevKit's 3.3V regulator.
- Gas sensor signals go through a 10k/20k divider plus 1µF filter. The buzzer signal goes
  through 1k. So no GPIO sees 5V, even with a cable in the wrong socket.
- Keyed, latching JST-XH sockets: 4-pin for 5V modules, 3-pin for 3V3 modules.
- A 5-pin socket for the INMP441 I2S mic (3V3, GND, WS, SCK, SD), plus one spare socket
  (GPIO25). The gas sensors moved to GPIO39/34 to make room for the mic's I2S pins.
- Optional external 5V input: screw terminal, then PTC fuse, then Schottky diode.
- Bulk caps: 470µF on 5V, 100µF on 3V3.
- Oval pads (2.6 × 1.7 mm) for a wider ring when hand drilling.
- The ESP32 stands vertically, with its antenna at the top edge and USB-C facing the bottom edge.

## Parts

| Ref | Part |
|-----|------|
| — | 2 × 1x19 female header, 2.54 mm (ESP32 DevKit 38-pin socket) |
| J1, J2, J5 | JST-XH 4-pin vertical header (MQ7, MQ2, BUZ) |
| J3 | JST-XH 5-pin vertical header (MIC - INMP441) |
| J4, J6 | JST-XH 3-pin vertical header (IO25, DHT) |
| J7 | 2-pin screw terminal, 5.08 mm (optional) |
| R1, R3 | 10k, 1/4 W |
| R2, R4 | 20k, 1/4 W |
| R5 | 1k, 1/4 W |
| R6 | 47 Ω, 1/4 W (3V3 filter) |
| C1, C2 | 1 µF ceramic, 2.54 mm lead pitch |
| C3 | 470 µF ≥6.3 V electrolytic, 6.3 mm body, 2.5 mm pitch (3V3 filter) |
| C4 | 470 µF ≥10 V electrolytic, ≤8 mm body, 3.5 mm pitch |
| F1 | Resettable PTC fuse, ~1.1 A hold, radial 5.08 mm (optional, with J7) |
| D1 | 1N5822 Schottky (optional, with J7) |
| — | 3 × M3 screws + standoffs |

## Before burning

1. **Mounting holes.** There are three: bottom-left, bottom-right and top-left. The
   top-right corner is where the antenna sits. If your case's standoffs are elsewhere, edit
   `MOUNT_HOLES` and rerun.
2. **Check the DevKit row spacing.** Most 38-pin boards are 25.4 mm (1.0") between rows;
   some clones are 24.13 mm. If yours differs, change `ESP_ROW_SPACING` and rerun.
3. Print `assembly-top-v1.5.svg` on paper and lay the DevKit on it. The red pin names must
   line up with your board's silkscreen.
4. **The buzzer at 5V** must be a module that sounds on HIGH, as the firmware assumes.

## After building

Re-run `CALIBRATE_CO` and `CALIBRATE_SMOKE` in clean air. The heaters now run at 5V and
the ADC sees 2/3 of AO, so the old thresholds no longer mean the same thing.

## Process notes

- The leftover copper is GND. Only 0.6 mm channels are burned around everything else.
- A small dot is burned at each pad centre. It etches into a pit that keeps the drill bit
  centred. Drill sizes are listed on the assembly print.
- The copper under the WiFi antenna end is cleared on purpose.
- Regenerate: `pip install shapely matplotlib`, then `python3 generate_pcb.py`. It needs
  `rsvg-convert` and ImageMagick for the PNG. It prints a clearance check (minimum 0.4 mm).
