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
| AD9850 module | ESP32/ESP32-C3/RP2040 over USB-serial, fixed amplitude (set with a fixed attenuator); firmware in `firmware/ad9850_card/` |

Other generators can be added by deriving from `GeneratorBase`.

## Status

Verified with the built-in simulation. Hardware paths (real scope, AD9850 firmware) are still being tested.

## License

MIT - see [LICENSE](LICENSE).
