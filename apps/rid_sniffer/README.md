# Phase 1: `rid_sniffer` — Wi-Fi & BLE Drone / Remote ID Detector

Passive, receive-only **Wi-Fi + BLE** drone detector for classic `esp32` (`ESP-WROOM-32D` + `CH340`).

## Detection Capabilities
- **Wi-Fi Promiscuous Mode (UK/CE channels 1–13, 2× priority dwell on channel 6):**
  - **OpenDroneID Wi-Fi Beacon** Vendor-Specific IE (`OUI FA:0B:BC`, type `0x0D`), including `Message Pack (0xF)`
  - **OpenDroneID Wi-Fi NAN** Service Discovery Action frames (`OUI 50:6F:9A`, type `0x13`, Service ID `88:69:19:9D:92:09`)
  - **DJI Enhanced Wi-Fi DroneID** Vendor IE (`OUI 26:37:12`, subcommands `0x10` flight telemetry & `0x11` flight purpose)
  - **DJI MAC OUIs** (full IEEE SZ DJI Technology block list through 2025) & **DJI Wi-Fi Direct SSID prefixes** (`DJI-`, `FLIP-`, `MINI-`, `MAVIC-`, `NEO-`, `AVATA-`, etc.)
- **BLE Passive Observer (NimBLE, `passive = 1`, `filter_duplicates = 0`):**
  - Cleanly time-sliced with Wi-Fi promiscuous mode so the classic ESP32 single 2.4 GHz radio stays stable with zero packet drops.
  - Decodes **OpenDroneID BLE** Service Data (`AD Type 0x16`, 16-bit UUID `0xFFFA`, app code `0x0D`) and stitches multi-packet Basic ID / Location / System / Operator ID frames per MAC.

## Build & Flash

```bash
source ~/esp/esp-idf/export.sh
cd apps/rid_sniffer
idf.py set-target esp32
idf.py -p /dev/cu.usbserial-10 -b 460800 build flash
```

## Kconfig Options (`idf.py menuconfig`)
Under **Drone Detector (Phase 1 RID Sniffer)**:
- `RID_LED_GPIO` (default `2`) & `RID_LED_ACTIVE_HIGH` (default `y`)
- `RID_WIFI_DWELL_MS` (default `180` ms) & `RID_WIFI_CH6_MULT` (default `2`)
- `RID_BLE_SLICE_MS` (default `450` ms) & `RID_BLE_EVERY_N_CH` (default `4`)
- `RID_EMIT_THROTTLE_MS` (default `500` ms)

## Serial CLI Commands (`115200` baud, send + Enter)
| Command | Action |
| :--- | :--- |
| `j` / `json` | NDJSON streaming mode (default, for `tools/viewer.html`) |
| `t` / `table` | Human-readable summary table mode (auto-refreshes every 2 s) |
| `p` / `print` | Print one-shot summary table without changing mode |
| `s` / `status` | Emit Wi-Fi channel, Wi-Fi/BLE packet counters, active count & queue drops |
| `c` / `clear` | Clear tracked drone table |
| `h` / `help` | Print command help |
