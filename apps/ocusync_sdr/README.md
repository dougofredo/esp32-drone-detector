# Phase 2: `ocusync_sdr` — On-Chip 2.4 GHz OcuSync RF Detector

Standalone, strictly **receive-only** 2.4 GHz DJI OcuSync RF presence detector built on [`ESPARGOS/esp-sdr`](https://github.com/ESPARGOS/esp-sdr) for classic `esp32` (`ESP-WROOM-32D` + `CH340`).

Detects **DJI OcuSync 2/3** (e.g. DJI Mini 3, Air 2S, Mavic 3) and **DJI OcuSync 4** (e.g. DJI Flip, Mini 4 Pro, Air 3) on-chip — even when Wi-Fi and Remote ID are completely disabled.

## How It Works
1. **Raw Baseband I/Q Capture (`sdr_capture.c`):**
   - Uses `ESPARGOS/esp-sdr`'s receive-only 64 KiB SRAM dump engine (`0x3ffe8000`–`0x3fff8000`) to sample raw 10-bit signed I/Q at **16.0 MS/s** (`16,380` samples ≈ `1.024 ms` per capture) with TX powered off (`rom_pbus_xpd_tx_off()`).
   - Sweeps six half-MHz 2.4 GHz centers (`2399.5`, `2414.5`, `2429.5`, `2444.5`, `2459.5`, `2474.5` MHz), spanning `2391.5`–`2482.5 MHz` with zero blind spots.
2. **Periodic-Folded OFDM Cyclic-Prefix Autocorrelation (`components/ocusync_dsp`):**
   - Unpacks DC-removed I/Q in-place (zero extra 64 KiB heap buffer) and computes sliding-window normalized cyclic-prefix correlation folded modulo exact OFDM symbol duration:
     - **OcuSync 2/3 (`15 kHz` spacing):** lag `L = 1067`, window `W = 68`, period `T = 1141.67` samples.
     - **OcuSync 4 (`30 kHz` spacing):** lag `L = 533`, window `W = 34`, period `T = 570.83` samples.
   - **False-positive rejection:**
     - Prime control lag (`L = 733`) vetoes narrowband CW tones, BLE GFSK, and residual LO leakage.
     - Wi-Fi 802.11g/n lag (`L = 51`, `312.5 kHz`) vetoes strong Wi-Fi bursts; 802.11ax (`78.125 kHz`) and broadband noise fail the Peak-to-Median Ratio (PMR) check.
   - Hardware AGC gain code (`words[k] >> 20`) + signal dBFS provide an estimated RF RSSI in dBm.

## Build & Flash

Requires the `third_party/esp-sdr` git submodule:

```bash
git submodule update --init --recursive
source ~/esp/esp-idf/export.sh
cd apps/ocusync_sdr
idf.py set-target esp32
idf.py -p /dev/cu.usbserial-10 -b 460800 build flash
```

## Kconfig Options (`idf.py menuconfig`)
Under **OcuSync SDR Detector (Phase 2)**:
- `OCUSYNC_LED_GPIO` (default `2`) & `OCUSYNC_LED_ACTIVE_HIGH` (default `y`)
- `OCUSYNC_CAPTURES_PER_FREQ` (default `4` snapshots per channel per sweep)
- `OCUSYNC_MIN_HITS_CONFIRM` (default `1`; raise to `2` for stricter impulse-noise filtering)

## Serial CLI Commands (`115200` baud, send + Enter)
| Command | Action |
| :--- | :--- |
| `s` / `status` | Print sweep count, captures, detections, active status & errors |
| `v` / `verbose` | Toggle live per-channel DSP diagnostics (`dbfs`, `agc`, `o2`, `o4`, `wifi`, `ctrl`) |
| `j` / `json` | Quiet NDJSON alerts-only mode (default, for `tools/viewer.html`) |
| `0`..`5` | Lock onto a single 2.4 GHz center (`0`=2399.5 … `5`=2474.5 MHz) |
| `a` / `all` | Resume full 2.4 GHz band sweep |
| `c` / `clear` | Reset detection counters & LED alert state |
| `h` / `help` | Print command help |
