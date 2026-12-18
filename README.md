# pico_noise_app

Python/tkinter application for measuring the **input-referred noise density (0.1 Hz - 1 MHz)** of a
low-noise amplifier with a PicoScope 4262/4264-class scope (2 channels, 16 bit, 10 MS/s).

## Workflow (three tabs)

1. **Gain calibration** - sine sweep. The generator signal goes directly to CH2 (reference) and through the
   amplifier to CH1. Adaptive amplitude and averaging; points that are too noisy are flagged and marked
   as untrusted. Result: `calibration_gain.txt`.
2. **Noise measurement** - amplifier input shorted/terminated, output into CH1. Ten consecutive
   measurements (low band 0.1 Hz resolution, high band 1 Hz resolution), optional start delay countdown,
   and a separate **GND NOISE** measurement (scope/setup noise with the input shorted) for power subtraction.
3. **Analysis** - noise density vs frequency (divided by the calibrated gain), averages, band noise with
   excluded ranges (e.g. mains harmonics), two cursors with a fixed results table, and
   loading/saving of complete measurement sets.

### Analysis graph controls

| Action | Result |
|---|---|
| Left / right click on the graph | set cursor A / B |
| Mouse wheel over the A or B frequency box | move that cursor (2 % per notch; **Shift** = 10 %, **Ctrl** = 0.2 %) |
| Mouse wheel on the graph | zoom X and Y around the pointer |
| **Ctrl** + wheel on the graph | zoom X only |
| **Shift** + wheel on the graph | zoom Y only |
| Reset view button | back to the automatic view (the view is kept while cursors move) |

## Requirements

- Python 3.9+ with tkinter
- `pip install numpy scipy matplotlib pyserial picosdk`
- PicoSDK installed (driver family **ps4000**, used by the 4262/4264)

## Run

```
python pico_noise_app.py             # GUI
python pico_noise_app.py --selftest  # headless simulation test (no hardware needed)
```

Choose port `SIM` in the GUI to try the application without hardware.

## Signal generators

| Generator | Notes |
|---|---|
| Scope built-in | up to 20 kHz on a 4262 |
| AD9833 card | ESP32 + AD9833 + MCP41010 (older card) |
| AD9850 module | ESP32-S3/C3 over USB-serial, fixed amplitude (set with a fixed attenuator); see below |

Other generators can be added by deriving from `GeneratorBase`.

## AD9850 module generator (firmware/ad9850_card)

An AD9850 DDS module (125 MHz) is controlled by an ESP32 over USB-serial (115200 baud, text commands).
The AD9850 output amplitude is fixed, so a resistive attenuator sets the level at the amplifier input.

**Commands** (one reply line each): `*IDN?`, `SET <f>` / `FREQ <f>` (Hz, suffixes `k`/`M` allowed),
`OFF`, `ON`, `INIT`, `STATUS` (or `?`), `HELP`, `MCLK <Hz>`. The application only needs `*IDN?`, `SET` and `OFF`.

**Arduino IDE settings (ESP32-S3 / C3):** board *ESP32S3 Dev Module* (or *ESP32C3 Dev Module*),
**USB CDC On Boot: Enabled** (otherwise `Serial` is not on the USB port and the card never answers).

**Pins** (edit at the top of the sketch):

| Signal | ESP32-S3 Zero | ESP32-C3 Zero |
|---|---|---|
| W_CLK | GPIO13 | GPIO4 |
| FQ_UD | GPIO2 | GPIO5 |
| D7 (serial data) | GPIO1 | GPIO6 |
| RESET | GPIO3 | GPIO7 |
| supply switch (optional) | - | GPIO3 |

**Serial mode strap** (AD9850 datasheet, fig. 10): D2 = 0 (GND), D1 = 1, D0 = 1. Start-up sequence: RESET pulse,
W_CLK pulse, FQ_UD pulse (enable serial mode); then 40 bits LSB first with W_CLK and a FQ_UD pulse to load.
The firmware does a RESET and powers the DAC down at power-up - without a RESET the AD9850 can start with a random
frequency and the DAC on.

**Logic levels:** the module runs from 5 V and needs a high level above 3.3 V on W_CLK, FQ_UD, D7 and RESET.
Direct connection from a 3.3 V ESP32 was unreliable (random lock-ups). It works with one N-channel logic-level
FET inverter per line (BSS138 / 2N7002 class):

```
GPIO --+-- gate           source -- GND
       +-- 100k to GND    drain  --+-- module input
                                   +-- 4.7k (1k..10k) to +5 V
```

The inverter inverts the line; the firmware compensates with `OUT_INVERT = true`
(set `false` for a direct connection or a non-inverting 74AHCT125 buffer). At idle all four FETs conduct, so the
pull-up value sets the static current (5 V / R per line).

**Other firmware options:** `CPU_MHZ = 80` lowers the ESP32 clock (about 30 mA less on an S3, less digital noise
next to a low-noise amplifier); `PIN_PWR` (optional) switches the module supply for noise measurements.

**Test without the scope:**

```
python tools/ad9850_console.py --list
python tools/ad9850_console.py COM5 --test      # automatic check, ends with RESULT: ALL OK
python tools/ad9850_console.py COM5             # interactive: set 1k / off / status / help
```

**Level at the amplifier input (example):** the module gives about 1.1 Vpp (200 ohm source). A two-stage resistive
attenuator (module - 1 k - node with 22 ohm to GND - 680 ohm - node with 22 ohm to GND) gives about 0.6 mVpp with a
21 ohm output impedance. Two low-impedance stages are used because a single stage needs a very large series resistor
whose parasitic capacitance would make the attenuation rise with frequency. Enter the measured level at the split
into "AD9850 level at split [mVpp]".

**Known artefact:** the 125 MHz clock leaks onto the output of the module (visible with a wide-band scope or coax,
not with a probe). The 4262 has 5 MHz bandwidth and the calibration only fits the known frequency, so it normally
does not matter; if it does, add an RC low-pass at the output connector of the box.

## Status

Verified with the built-in simulation. The AD9850 generator and its firmware are working on the bench
(tested up to 40 MHz); the full chain with a real scope and amplifier is still being tested.

## License

MIT - see [LICENSE](LICENSE).
