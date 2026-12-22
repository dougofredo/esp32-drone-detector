# esp32-drone-detector

![esp32-drone-detector schematic banner](docs/banner.jpg)

A strictly **passive, receive-only** 2.4 GHz drone detector built for cheap classic ESP32 development boards (`ESP-WROOM-32D` + `CH340`, ~£4) with **zero external SDR hardware**.

It combines two standalone ESP-IDF firmware phases that share a unified **NDJSON** serial stream and a zero-dependency **WebSerial live dashboard**:

1. **Phase 1 — `apps/rid_sniffer` (Wi-Fi + BLE Remote ID & DJI Wi-Fi):**
   Passively decodes ASTM F3411 / ASD-STAN OpenDroneID (Wi-Fi Beacon, Wi-Fi NAN, BLE `0xFFFA`), DJI Enhanced Wi-Fi DroneID (`26:37:12`), and DJI MAC OUIs / Wi-Fi Direct SSIDs.
2. **Phase 2 — `apps/ocusync_sdr` (On-Chip OcuSync 2/3/4 RF Detector):**
   Built on [`ESPARGOS/esp-sdr`](https://github.com/ESPARGOS/esp-sdr), bypasses the ESP32 Wi-Fi modem to capture raw **16 MS/s 10-bit baseband I/Q** snapshots (16,380 samples ≈ 1.024 ms) and runs on-chip **periodic-folded OFDM cyclic-prefix autocorrelation** to detect DJI **OcuSync 2/3 (15 kHz)** and **OcuSync 4 (30 kHz)** bursts **even when Wi-Fi and Remote ID are completely off**.

> **Receive-Only & Legal Notice:** Both firmware phases are strictly passive RX. Phase 1 never associates, actively scans, advertises, or calls `esp_wifi_80211_tx()`; Phase 2 powers off the RF TX path (`rom_pbus_xpd_tx_off()`) and uses receive-only DC recalibration. No jamming, spoofing, or RF transmission is implemented. Check local radio reception laws in your jurisdiction.

---

## Architecture Overview

```text
                       2.4 GHz Airspace (Passive RX Only)
                                      │
          ┌───────────────────────────┴───────────────────────────┐
          ▼                                                       ▼
┌──────────────────────────────┐               ┌──────────────────────────────┐
│  Board 1: apps/rid_sniffer   │               │  Board 2: apps/ocusync_sdr   │
│  Wi-Fi Promiscuous (Ch 1-13) │               │  esp-sdr 16 MS/s Raw I/Q     │
│  + NimBLE Passive Observer   │               │  2399.5 .. 2474.5 MHz Sweep  │
│  ──────────────────────────  │               │  ──────────────────────────  │
│  • OpenDroneID Beacon & NAN  │               │  • Periodic-Folded CP Corr   │
│  • OpenDroneID BLE (0xFFFA)  │               │  • OcuSync 2/3 (15 kHz)      │
│  • DJI DroneID IE (26:37:12) │               │  • OcuSync 4   (30 kHz)      │
│  • DJI OUIs & SSID Prefixes  │               │  • Rejects Wi-Fi / BLE / CW  │
└──────────────┬───────────────┘               └──────────────┬───────────────┘
               │ NDJSON @ 115200 baud (CH340 UART0)           │
               └──────────────────────┬───────────────────────┘
                                      ▼
                       tools/viewer.html (WebSerial UI)
                  Live Drone Table • RSSI Bars • OSM Links • Export
```

---

## Verified Hardware & Benchmark Results

Tested on **Binghe `ESP-WROOM-32D` (`ESP32-D0WD-V3`, 4 MB flash, `CH340` UART)** with ESP-IDF v5.5:

- **Phase 1 (`rid_sniffer`):** Stable Wi-Fi + NimBLE time-slicing with `0` queue drops and `0` false positives across thousands of home Wi-Fi management frames and BLE advertisements.
- **Phase 2 (`ocusync_sdr`):** Verified live against a **DJI Mini 3 (OcuSync 2.0, UK sub-250 g battery, Remote ID OFF)**:
  - Exact hardware capture rate: `16,380` samples in **`1,024–1,025 µs`** (`16.0 MS/s`), `0` capture errors.
  - Idle home 2.4 GHz baseline: `PMR = 1.13–1.69×`, **`0` false positives**.
  - Live DJI Mini 3 detection: locked cleanly as **`O2/O3-15k`** across hopping centers (`2399.5`–`2474.5 MHz`) with **`peak_rho = 0.907`** and **`PMR = 7.43×`**.

---

## Repository Layout

```text
.
├── apps/
│   ├── rid_sniffer/          # Phase 1: Wi-Fi + BLE OpenDroneID & DJI Wi-Fi firmware
│   └── ocusync_sdr/          # Phase 2: 16 MS/s esp-sdr OcuSync 2/3/4 RF detector
├── components/
│   ├── odid_parser/          # Pure C99 OpenDroneID + DJI IE parser & drone tracker
│   └── ocusync_dsp/          # Pure C99 periodic-folded OFDM CP autocorrelation DSP
├── docs/
│   └── banner.jpg            # Repository schematic hero banner
├── tests/                    # Host-side C unit tests (macOS / Linux, no ESP32 needed)
├── tools/
│   └── viewer.html           # Offline single-file WebSerial companion dashboard
└── third_party/
    └── esp-sdr/              # Git submodule: ESPARGOS/esp-sdr
```

---

## Quick Start

### 1. Clone with Submodules

```bash
git clone --recurse-submodules https://github.com/dougofredo/esp32-drone-detector.git
cd esp32-drone-detector
```

*(If you already cloned without `--recurse-submodules`, run `git submodule update --init --recursive`.)*

### 2. Run Host-Side Unit Tests (No Hardware Required)

Both the OpenDroneID/DJI packet parser and the OcuSync 2/3/4 OFDM DSP engine compile and run natively on macOS/Linux:

```bash
cmake -S tests -B tests/build -G Ninja
cmake --build tests/build
./tests/build/test_odid_parser
./tests/build/test_ocusync_dsp
```

### 3. Install & Activate ESP-IDF v5.x

```bash
mkdir -p ~/esp && cd ~/esp
git clone -b v5.4 --recursive https://github.com/espressif/esp-idf.git
cd ~/esp/esp-idf && ./install.sh esp32
source ~/esp/esp-idf/export.sh
```

*(Also tested cleanly on ESP-IDF v5.5.)*

### 4. Build & Flash

Find your CH340 USB serial port on macOS/Linux:
```bash
# macOS
ls /dev/cu.usbserial*
# Linux
ls /dev/ttyUSB*
```

**Phase 1 — Wi-Fi/BLE Remote ID & DJI Wi-Fi (`apps/rid_sniffer`):**
```bash
cd apps/rid_sniffer
idf.py set-target esp32
idf.py -p /dev/cu.usbserial-10 -b 460800 build flash
```

**Phase 2 — OcuSync 2/3/4 RF SDR Detector (`apps/ocusync_sdr`):**
```bash
cd apps/ocusync_sdr
idf.py set-target esp32
idf.py -p /dev/cu.usbserial-10 -b 460800 build flash
```

> **CH340 tip:** If flashing fails to sync, hold the board's **BOOT** button while `Connecting...` appears, or lower `-b 460800` to `-b 115200`.

### 5. Open the Live WebSerial Dashboard

Serve `tools/` locally so Chrome/Edge/Brave enables the WebSerial API:

```bash
python3 -m http.server 8080 -d tools
```

Open **`http://localhost:8080/viewer.html`** in **Google Chrome, Edge, or Brave**, click **Connect CH340** (`115200` baud), and select your `USB Serial` port.

---

## LED Status Indicators (GPIO2)

Both apps drive the on-board blue LED (`GPIO2`, configurable via `idf.py menuconfig`):
- **Slow intermittent pulse (every ~2 s):** Scanning normally, no drone detected in the last 10 seconds.
- **Fast continuous blink:** Drone detected within the last 10 seconds — blink rate speeds up as signal strength (RSSI) increases.

---

## NDJSON Output & Serial Commands

Both apps stream newline-delimited JSON at `115200` baud:

**Phase 1 example (`wifi_rid` / `ble_rid` / `dji_wifi`):**
```json
{"timestamp_ms":1600,"source":"ble_rid","mac":"DE:AD:BE:EF:01:02","rssi":-44,"channel":37,"drone_id":"1581F7FLIP0000001","operator_id":"GBR-OP-FLIPTEST","lat":51.4545130,"lon":-2.5879100,"alt_m":18.0,"speed_mps":3.50,"pilot_lat":51.4540000,"pilot_lon":-2.5875000}
```

**Phase 2 example (`ocusync_rf`):**
```json
{"timestamp_ms":308160,"source":"ocusync_rf","mac":"RF:18:0E:32:02:00","rssi":-72,"channel":2414,"freq_mhz":2414.5,"drone_id":"DJI O2/O3-15k @ 2414.5MHz","operator_id":null,"lat":null,"lon":null,"alt_m":null,"speed_mps":null,"pilot_lat":null,"pilot_lon":null,"mode":"O2/O3-15k","peak_rho":0.887,"pmr":6.68,"dbfs":-14.7,"agc":42}
```

See per-app documentation for full CLI commands and Kconfig options:
- [Phase 1 Documentation (`apps/rid_sniffer/README.md`)](apps/rid_sniffer/README.md)
- [Phase 2 Documentation (`apps/ocusync_sdr/README.md`)](apps/ocusync_sdr/README.md)

---

## Known Limitations & Roadmap

- **2.4 GHz only on classic `ESP-WROOM-32D`:** Drones operating purely on 5.8 GHz will not be heard until they transmit on 2.4 GHz (an ESP32-C5 port would add 5.8 GHz coverage).
- **BLE 4.2 on classic ESP32:** Phase 1 decodes legacy BLE Remote ID advertisements (`0xFFFA`), not BLE 5 Long Range Extended Advertising.
- **Phase 2 telemetry stretch goal:** Currently detects OcuSync 2/3/4 RF presence, subcarrier mode, frequency, and estimated RSSI. Future work can add OcuSync 2.0 Zadoff-Chu (`N = 601`, roots `600` & `147`) preamble correlation and DroneID demodulation.

---

## Credits & License

- Raw ESP32 baseband I/Q capture & receive-only DC recalibration built on **[ESPARGOS/esp-sdr](https://github.com/ESPARGOS/esp-sdr)** (GPLv3).
- OpenDroneID framing per **ASTM F3411-22a / ASD-STAN prEN 4709-002**.
- DJI Wi-Fi Vendor IE (`26:37:12`) structure based on open-source research from **Kismet** and **dji_droneid**.

Licensed under the **GNU General Public License v3.0** — see [LICENSE](LICENSE).
